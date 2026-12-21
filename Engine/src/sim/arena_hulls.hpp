#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <set>
#include <unordered_map>
#include <vector>

#include "formats/gmf.hpp"
#include "sim/physics_world.hpp"

namespace ra2::sim {

// Decomposes a GMF arena collision mesh into convex HullParts in body-local draw space (`origin0Draw` subtracted,
// Z negated). Annular meshes (such as FlexTop's tabletop ring with a center pit hole) are sliced into adjacent
// radial spoke sectors so the center hole stays completely open while remaining convex per sub-shape.
// When `hollowShell` is true, non-annular concave meshes (e.g. Hamster Ball, Drum fan) are built as thin
// extruded triangle/coplanar-quad shell patches (up to 1024 patches per component) so interiors stay hollow.
inline std::vector<PhysicsWorld::HullPart> buildDynamicArenaHulls(
    const GmfObject& o, const Mat4& bodyWorldTm, V3 origin0Draw, float friction = 0.4f, bool hollowShell = false) {
    std::vector<PhysicsWorld::HullPart> out;
    if (o.mesh.verts.empty() || o.mesh.faces.empty()) return out;

    auto xf = [&](const Vec3& v) -> Vec3 {
        return {
            v.x * bodyWorldTm.m[0][0] + v.y * bodyWorldTm.m[1][0] + v.z * bodyWorldTm.m[2][0] + bodyWorldTm.m[3][0],
            v.x * bodyWorldTm.m[0][1] + v.y * bodyWorldTm.m[1][1] + v.z * bodyWorldTm.m[2][1] + bodyWorldTm.m[3][1],
            -(v.x * bodyWorldTm.m[0][2] + v.y * bodyWorldTm.m[1][2] + v.z * bodyWorldTm.m[2][2] + bodyWorldTm.m[3][2]),
        };
    };
    auto vSub = [](Vec3 a, Vec3 b) -> Vec3 { return {a.x - b.x, a.y - b.y, a.z - b.z}; };
    auto vAdd = [](Vec3 a, Vec3 b) -> Vec3 { return {a.x + b.x, a.y + b.y, a.z + b.z}; };
    auto vMul = [](Vec3 a, float s) -> Vec3 { return {a.x * s, a.y * s, a.z * s}; };
    auto vDot = [](Vec3 a, Vec3 b) -> float { return a.x * b.x + a.y * b.y + a.z * b.z; };
    auto vCross = [](Vec3 a, Vec3 b) -> Vec3 {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };
    auto vLen = [&](Vec3 a) -> float { return std::sqrt(vDot(a, a)); };

    const size_t nv = o.mesh.verts.size();
    const size_t nf = o.mesh.faces.size();
    std::vector<Vec3> localVerts(nv);
    for (size_t i = 0; i < nv; ++i) {
        const Vec3 w = xf(o.mesh.verts[i]);
        localVerts[i] = {w.x - origin0Draw.x, w.y - origin0Draw.y, w.z - origin0Draw.z};
    }

    // Partition faces into connected components by shared vertex index.
    std::vector<std::vector<size_t>> v2f(nv);
    for (size_t fi = 0; fi < nf; ++fi) {
        for (int c = 0; c < 3; ++c) {
            const int vi = o.mesh.faces[fi][c];
            if (vi >= 0 && static_cast<size_t>(vi) < nv) v2f[vi].push_back(fi);
        }
    }

    std::vector<bool> visited(nf, false);
    std::vector<size_t> stack;
    for (size_t startF = 0; startF < nf; ++startF) {
        if (visited[startF]) continue;
        visited[startF] = true;
        stack.clear();
        stack.push_back(startF);
        std::vector<int> compVerts;
        std::vector<size_t> compFaceIds;
        std::set<int> seenVerts;
        size_t compFaces = 0;
        while (!stack.empty()) {
            const size_t fi = stack.back();
            stack.pop_back();
            ++compFaces;
            compFaceIds.push_back(fi);
            for (int c = 0; c < 3; ++c) {
                const int vi = o.mesh.faces[fi][c];
                if (vi < 0 || static_cast<size_t>(vi) >= nv) continue;
                if (seenVerts.insert(vi).second) compVerts.push_back(vi);
                for (size_t nfi : v2f[vi]) {
                    if (!visited[nfi]) {
                        visited[nfi] = true;
                        stack.push_back(nfi);
                    }
                }
            }
        }
        if (compVerts.size() < 4) continue;

        float cx = 0.f, cz = 0.f;
        for (int vi : compVerts) {
            cx += localVerts[vi].x;
            cz += localVerts[vi].z;
        }
        cx /= static_cast<float>(compVerts.size());
        cz /= static_cast<float>(compVerts.size());

        float minR = 1e9f, maxR = 0.f;
        float minY = 1e9f, maxY = -1e9f;
        for (int vi : compVerts) {
            const float r = std::hypot(localVerts[vi].x - cx, localVerts[vi].z - cz);
            minR = std::min(minR, r);
            maxR = std::max(maxR, r);
            minY = std::min(minY, localVerts[vi].y);
            maxY = std::max(maxY, localVerts[vi].y);
        }

        // Annular / ring component (e.g. FlexTop tabletop with center pit hole): decompose by radial spokes.
        if (maxR > 1e-3f && minR > 0.1f * maxR && (maxY - minY) < 0.6f * maxR && compFaces >= 24) {
            struct VertAngle {
                int vi;
                float ang;
                int spoke = -1;
            };
            std::vector<VertAngle> va;
            va.reserve(compVerts.size());
            std::vector<float> allAngs;
            allAngs.reserve(compVerts.size());
            for (int vi : compVerts) {
                const float a = std::atan2(localVerts[vi].z - cz, localVerts[vi].x - cx);
                va.push_back({vi, a, -1});
                allAngs.push_back(a);
            }
            std::sort(allAngs.begin(), allAngs.end());
            std::vector<float> spokes;
            for (float a : allAngs) {
                if (spokes.empty() || std::fabs(a - spokes.back()) > 0.04f) {
                    spokes.push_back(a);
                }
            }
            // Merge wrap-around seam if first (~ -pi) and last (~ +pi) represent the same radial spoke.
            constexpr float kTwoPi = 6.28318530718f;
            if (spokes.size() > 1 && std::fabs((spokes.front() + kTwoPi) - spokes.back()) < 0.04f) {
                spokes.pop_back();
            }
            if (spokes.size() >= 3) {
                for (auto& item : va) {
                    int best = 0;
                    float bestDiff = 1e9f;
                    for (size_t k = 0; k < spokes.size(); ++k) {
                        float d = std::fabs(item.ang - spokes[k]);
                        if (d > 3.14159265f) d = kTwoPi - d;
                        if (d < bestDiff) {
                            bestDiff = d;
                            best = static_cast<int>(k);
                        }
                    }
                    item.spoke = best;
                }
                for (size_t k = 0; k < spokes.size(); ++k) {
                    const int s0 = static_cast<int>(k);
                    const int s1 = static_cast<int>((k + 1) % spokes.size());
                    PhysicsWorld::HullPart hp;
                    hp.friction = friction;
                    for (const auto& item : va) {
                        if (item.spoke == s0 || item.spoke == s1) {
                            const Vec3& p = localVerts[item.vi];
                            hp.xyz.insert(hp.xyz.end(), {p.x, p.y, p.z});
                        }
                    }
                    if (hp.xyz.size() >= 12) out.push_back(std::move(hp));
                }
                continue;
            }
        }

        // Hollow concave shell (e.g. Hamster Ball, Drum fan, Lava Island): thin per-face / merged-quad slabs.
        if (hollowShell && compFaces >= 8) {
            constexpr size_t kMaxShellPatches = 1024;
            constexpr float kHalfThick = 0.06f;
            const size_t cfCount = compFaceIds.size();
            std::vector<Vec3> fNorm(cfCount);
            std::vector<bool> fValid(cfCount, false);
            std::vector<bool> fUsed(cfCount, false);
            std::unordered_map<std::uint64_t, std::vector<size_t>> edgeMap;
            edgeMap.reserve(cfCount * 3);
            auto edgeKey = [](int a, int b) -> std::uint64_t {
                const std::uint32_t lo = static_cast<std::uint32_t>(std::min(a, b));
                const std::uint32_t hi = static_cast<std::uint32_t>(std::max(a, b));
                return (static_cast<std::uint64_t>(lo) << 32) | hi;
            };
            for (size_t ci = 0; ci < cfCount; ++ci) {
                const auto& f = o.mesh.faces[compFaceIds[ci]];
                if (f[0] < 0 || f[1] < 0 || f[2] < 0 ||
                    static_cast<size_t>(f[0]) >= nv || static_cast<size_t>(f[1]) >= nv ||
                    static_cast<size_t>(f[2]) >= nv) continue;
                const Vec3 cr = vCross(vSub(localVerts[f[1]], localVerts[f[0]]),
                                       vSub(localVerts[f[2]], localVerts[f[0]]));
                const float cl = vLen(cr);
                if (cl < 1e-6f) continue;
                fNorm[ci] = vMul(cr, 1.f / cl);
                fValid[ci] = true;
                for (int e = 0; e < 3; ++e) {
                    edgeMap[edgeKey(f[e], f[(e + 1) % 3])].push_back(ci);
                }
            }

            std::vector<PhysicsWorld::HullPart> shellParts;
            bool overBudget = false;
            auto emitPatch = [&](const int* vIdx, int count, Vec3 nUnit) {
                if (shellParts.size() >= kMaxShellPatches) {
                    overBudget = true;
                    return;
                }
                PhysicsWorld::HullPart hp;
                hp.friction = friction;
                hp.xyz.reserve(static_cast<size_t>(count) * 6);
                const Vec3 off = vMul(nUnit, kHalfThick);
                for (int k = 0; k < count; ++k) {
                    const Vec3 pTop = vAdd(localVerts[vIdx[k]], off);
                    const Vec3 pBot = vSub(localVerts[vIdx[k]], off);
                    hp.xyz.insert(hp.xyz.end(), {pTop.x, pTop.y, pTop.z, pBot.x, pBot.y, pBot.z});
                }
                shellParts.push_back(std::move(hp));
            };

            for (size_t ci = 0; ci < cfCount && !overBudget; ++ci) {
                if (!fValid[ci] || fUsed[ci]) continue;
                fUsed[ci] = true;
                const auto& f0 = o.mesh.faces[compFaceIds[ci]];
                const Vec3 n0 = fNorm[ci];
                bool merged = false;

                for (int e = 0; e < 3 && !merged; ++e) {
                    const int opp0 = f0[e];
                    const int e0 = f0[(e + 1) % 3];
                    const int e1 = f0[(e + 2) % 3];
                    auto it = edgeMap.find(edgeKey(e0, e1));
                    if (it == edgeMap.end()) continue;
                    for (size_t cj : it->second) {
                        if (cj == ci || !fValid[cj] || fUsed[cj]) continue;
                        if (vDot(n0, fNorm[cj]) <= 0.995f) continue;
                        const auto& f1 = o.mesh.faces[compFaceIds[cj]];
                        int w = -1;
                        for (int k = 0; k < 3; ++k) {
                            if (f1[k] != e0 && f1[k] != e1) { w = f1[k]; break; }
                        }
                        if (w < 0 || w == opp0) continue;
                        if (std::fabs(vDot(vSub(localVerts[w], localVerts[opp0]), n0)) >= 0.01f) continue;
                        const int quad[4] = {opp0, e0, w, e1};
                        bool convex = true;
                        for (int k = 0; k < 4; ++k) {
                            const Vec3 a = localVerts[quad[k]];
                            const Vec3 b = localVerts[quad[(k + 1) % 4]];
                            const Vec3 c = localVerts[quad[(k + 2) % 4]];
                            if (vDot(vCross(vSub(b, a), vSub(c, b)), n0) <= 1e-6f) {
                                convex = false;
                                break;
                            }
                        }
                        if (convex) {
                            fUsed[cj] = true;
                            emitPatch(quad, 4, n0);
                            merged = true;
                            break;
                        }
                    }
                }
                if (!merged) {
                    const int tri[3] = {f0[0], f0[1], f0[2]};
                    emitPatch(tri, 3, n0);
                }
            }
            if (!overBudget && !shellParts.empty()) {
                out.insert(out.end(), std::make_move_iterator(shellParts.begin()),
                           std::make_move_iterator(shellParts.end()));
                continue;
            }
        }

        // Solid / convex component (e.g. edge bumper curbs).
        PhysicsWorld::HullPart hp;
        hp.friction = friction;
        hp.xyz.reserve(compVerts.size() * 3);
        for (int vi : compVerts) {
            const Vec3& p = localVerts[vi];
            hp.xyz.insert(hp.xyz.end(), {p.x, p.y, p.z});
        }
        out.push_back(std::move(hp));
    }
    return out;
}

}  // namespace ra2::sim
