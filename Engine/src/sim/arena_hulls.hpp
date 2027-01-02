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
        // Flat 0-thickness horizontal plates (e.g. rwarena pitcover) extrude 5 cm downward so the top face
        // sits flush at y = authoredY instead of triggering buildCompoundShape's centered fallback box lip.
        const bool flatHorizSheet = ((maxY - minY) < 1e-3f && maxR > 0.05f);
        PhysicsWorld::HullPart hp;
        hp.friction = friction;
        hp.xyz.reserve(compVerts.size() * (flatHorizSheet ? 6 : 3));
        for (int vi : compVerts) {
            const Vec3& p = localVerts[vi];
            hp.xyz.insert(hp.xyz.end(), {p.x, p.y, p.z});
            if (flatHorizSheet) {
                hp.xyz.insert(hp.xyz.end(), {p.x, p.y - 0.05f, p.z});
            }
        }
        out.push_back(std::move(hp));
    }
    return out;
}

// Seals two modeling defects in lt_rwarena/rwarena.gmf (and rwarena3.gmf / rwarena3sumo.gmf)
// arena_collision mesh (Jolt Y-up space):
//  1) All 12 North/South wall panels (z = +/-15.92..16.40) float at y = 0.024 above the y = 0 floor,
//     allowing 4.7 mm dragging skirts (Shogun, UnDeadbeat) to wedge into the 2.4 cm undercut slot.
//  2) 18 vertical gaps (14.5-19.3 cm wide) sit between adjacent perimeter wall panels on all 4 sides.
// Snaps the floating North/South wall bottoms down to y = 0.0 and emits inward-facing quads across
// the panel-to-panel gaps (matched to actual wall height) so thin skirts slide cleanly without snagging.
inline void patchRwarenaWallSeams(std::vector<float>& verts, std::vector<std::uint32_t>& idx) {
    if (verts.empty() || idx.empty()) return;
    float nsMaxY = 0.f;
    float ewMaxY = 0.f;
    for (size_t i = 0; i + 2 < verts.size(); i += 3) {
        const float x = verts[i];
        float& y = verts[i + 1];
        const float z = verts[i + 2];
        if (y > 0.01f && y < 0.035f && std::fabs(z) > 15.8f) {
            y = 0.0f;
        }
        if (y > 0.5f && y < 3.0f) {
            if (std::fabs(z) > 15.8f && std::fabs(z) < 17.0f) {
                nsMaxY = std::max(nsMaxY, y);
            }
            if (std::fabs(x) > 19.8f && std::fabs(x) < 21.0f) {
                ewMaxY = std::max(ewMaxY, y);
            }
        }
    }
    if (nsMaxY < 0.5f) nsMaxY = 2.220f;
    if (ewMaxY < 0.5f) ewMaxY = 2.196f;
    // Flip inside-out pit shaft walls and pit bottom triangles in rwarena.gmf (z in [-6.05, -1.95],
    // center z = -4.0) and Z-mirrored rwarena3.gmf / rwarena3sumo.gmf (z in [+1.95, +6.05], center z = +4.0)
    // so walls face inward and the pit floor faces +Y instead of letting bots clip straight through backfaces.
    for (size_t t = 0; t + 2 < idx.size(); t += 3) {
        const std::uint32_t i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
        if (static_cast<size_t>(i0) * 3 + 2 >= verts.size() ||
            static_cast<size_t>(i1) * 3 + 2 >= verts.size() ||
            static_cast<size_t>(i2) * 3 + 2 >= verts.size()) continue;
        const V3 a{verts[i0 * 3], verts[i0 * 3 + 1], verts[i0 * 3 + 2]};
        const V3 b{verts[i1 * 3], verts[i1 * 3 + 1], verts[i1 * 3 + 2]};
        const V3 c{verts[i2 * 3], verts[i2 * 3 + 1], verts[i2 * 3 + 2]};
        auto inPitXZ = [](const V3& p) {
            return p.x >= 7.95f && p.x <= 12.05f && std::fabs(p.z) >= 1.95f && std::fabs(p.z) <= 6.05f;
        };
        if (!inPitXZ(a) || !inPitXZ(b) || !inPitXZ(c)) continue;
        if ((a.z < 0.f) != (b.z < 0.f) || (a.z < 0.f) != (c.z < 0.f)) continue;
        const float minY = std::min({a.y, b.y, c.y});
        if (minY >= -0.5f) continue;
        const float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
        const float vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
        const float nx = uy * vz - uz * vy;
        const float ny = uz * vx - ux * vz;
        const float nz = ux * vy - uy * vx;
        const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl < 1e-6f) continue;
        if (std::fabs(ny) > 0.7f * nl) {
            if (ny < 0.f) std::swap(idx[t + 1], idx[t + 2]);
        } else if (std::fabs(ny) < 0.3f * nl) {
            const float mx = (a.x + b.x + c.x) / 3.f;
            const float mz = (a.z + b.z + c.z) / 3.f;
            const float pitCenterZ = (a.z < 0.f) ? -4.0f : 4.0f;
            if (nx * (9.99f - mx) + nz * (pitCenterZ - mz) < 0.f) {
                std::swap(idx[t + 1], idx[t + 2]);
            }
        }
    }
    auto emitQuad = [&](V3 a, V3 b, V3 c, V3 d) {
        const std::uint32_t base = static_cast<std::uint32_t>(verts.size() / 3);
        verts.insert(verts.end(), {a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z});
        idx.insert(idx.end(), {base + 0, base + 1, base + 2, base + 0, base + 2, base + 3});
    };
    // North/South walls (z = +/-15.920, y = 0..nsMaxY)
    constexpr float kZGaps[5][2] = {
        {-13.529f, -13.367f},
        { -6.802f,  -6.656f},
        { -0.091f,   0.091f},
        {  6.656f,   6.802f},
        { 13.367f,  13.529f},
    };
    for (const auto& g : kZGaps) {
        const float x0 = g[0], x1 = g[1];
        // Z+ inward normal (-Z)
        emitQuad({x0, 0.f, 15.920f}, {x0, nsMaxY, 15.920f}, {x1, nsMaxY, 15.920f}, {x1, 0.f, 15.920f});
        // Z- inward normal (+Z)
        emitQuad({x0, 0.f, -15.920f}, {x1, 0.f, -15.920f}, {x1, nsMaxY, -15.920f}, {x0, nsMaxY, -15.920f});
    }
    // East/West walls (x = +/-19.935, y = 0..ewMaxY)
    constexpr float kXGaps[4][2] = {
        {-8.150f, -7.955f},
        {-4.121f, -3.975f},
        { 3.975f,  4.120f},
        { 7.955f,  8.150f},
    };
    for (const auto& g : kXGaps) {
        const float z0 = g[0], z1 = g[1];
        // X+ inward normal (-X)
        emitQuad({19.935f, 0.f, z0}, {19.935f, 0.f, z1}, {19.935f, ewMaxY, z1}, {19.935f, ewMaxY, z0});
        // X- inward normal (+X)
        emitQuad({-19.935f, 0.f, z0}, {-19.935f, ewMaxY, z0}, {-19.935f, ewMaxY, z1}, {-19.935f, 0.f, z1});
    }
}

// Identifies Battlebox (BATTLEBOX_2_0/arena.gmf) across DSL 2.1 / 2.2 / 2.6 / Starcore / NAR AI.
inline bool isBattleboxArenaPath(const std::string& path) {
    std::string low = path;
    for (char& c : low) {
        if (c == '\\') c = '/';
        else c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return low.find("battlebox_2_0") != std::string::npos && low.find("arena.gmf") != std::string::npos;
}

// Fixes authoring bugs strictly in BATTLEBOX_2_0/arena.gmf:
//  1) hammerhinge3 & hammerhinge4 had copy-pasted b1="Box252" instead of their actual overlapping
//     static pedestals ("Box254" for Box178, "Box256" for Box40), causing hammers 3 & 4 to jam permanently.
//  2) Projects distant hinge anchor points onto the hinge line closest to the child body's center.
//     In Battlebox, Hinge01/02 and saw_hinge..05 place `hg.point` 62.4-65.3 m *along* the hinge axis
//     (true perpendicular radius R_perp is only 1.55-1.65 m!). Sliding the anchor along the axis leaves
//     the exact hinge geometry and flip arc 100% identical to DSL while eliminating massive lever-arm
//     solver drift, plate wobble, and floating/misaligned killsaws.
inline void patchBattleboxHinges(std::vector<GmfHinge>& hinges, const std::vector<GmfObject>& objects,
                                 const std::vector<GmfBodyTm>& bodies) {
    auto ieq = [](const std::string& a, const std::string& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i) {
            if (std::tolower(static_cast<unsigned char>(a[i])) !=
                std::tolower(static_cast<unsigned char>(b[i]))) return false;
        }
        return true;
    };
    auto findChildCom = [&](const std::string& bodyName, Vec3& outCom) -> bool {
        const Mat4* bodyTm = nullptr;
        for (const GmfBodyTm& b : bodies) {
            if (ieq(b.name, bodyName)) { bodyTm = &b.tm; break; }
        }
        if (!bodyTm) return false;
        for (const GmfObject& o : objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.verts.empty() && ieq(o.name, bodyName)) {
                double sx = 0.0, sy = 0.0, sz = 0.0;
                for (const Vec3& v : o.mesh.verts) {
                    sx += v.x * bodyTm->m[0][0] + v.y * bodyTm->m[1][0] + v.z * bodyTm->m[2][0] + bodyTm->m[3][0];
                    sy += v.x * bodyTm->m[0][1] + v.y * bodyTm->m[1][1] + v.z * bodyTm->m[2][1] + bodyTm->m[3][1];
                    sz += v.x * bodyTm->m[0][2] + v.y * bodyTm->m[1][2] + v.z * bodyTm->m[2][2] + bodyTm->m[3][2];
                }
                const double inv = 1.0 / static_cast<double>(o.mesh.verts.size());
                outCom = {static_cast<float>(sx * inv), static_cast<float>(sy * inv), static_cast<float>(sz * inv)};
                return true;
            }
        }
        outCom = {bodyTm->m[3][0], bodyTm->m[3][1], bodyTm->m[3][2]};
        return true;
    };

    for (GmfHinge& hg : hinges) {
        std::string low = hg.name;
        for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (low == "hammerhinge3" && hg.b1 == "Box252") hg.b1 = "Box254";
        else if (low == "hammerhinge4" && hg.b1 == "Box252") hg.b1 = "Box256";

        const float axLen = std::sqrt(hg.axis.x * hg.axis.x + hg.axis.y * hg.axis.y + hg.axis.z * hg.axis.z);
        if (axLen < 1e-6f) continue;
        const Vec3 ax{hg.axis.x / axLen, hg.axis.y / axLen, hg.axis.z / axLen};
        Vec3 com{};
        if (!findChildCom(hg.b2, com)) continue;
        const float dx = com.x - hg.point.x;
        const float dy = com.y - hg.point.y;
        const float dz = com.z - hg.point.z;
        const float proj = dx * ax.x + dy * ax.y + dz * ax.z;
        if (std::fabs(proj) > 0.5f) {
            hg.point = {hg.point.x + ax.x * proj, hg.point.y + ax.y * proj, hg.point.z + ax.z * proj};
        }
    }
}

// Decides whether a positive-volume arena collision mesh enclosing all spawn AABBs is an
// outward-wound hollow room shell (Stock Box/Compressor/Electric/Half/KOTH/ParkingLot, DSLDrum/DSLSpinner)
// that must be flipped inward, vs. a correctly-wound solid slab/wall-ring arena (RWRA2/RW2004 Abandoned
// Subway, RW Studio 3/7/Tenny, Tokyo, RW Live, RW Facility, DSLTourney, SchoolYard) that must stay as-is.
inline bool shouldFlipArenaShellInward(const std::vector<Vec3>& pv,
                                       const std::vector<std::array<std::uint32_t, 3>>& tris,
                                       const Vec3& lo, const Vec3& hi,
                                       double vol6,
                                       const std::vector<Mat4>* arenaSpawns) {
    if (!arenaSpawns || arenaSpawns->empty() || vol6 <= 0.0 || tris.empty()) return false;
    for (const Mat4& sp : *arenaSpawns) {
        const float sx = sp.m[3][0], sy = sp.m[3][1], sz = -sp.m[3][2];
        if (sx < lo.x || sx > hi.x || sy < lo.y || sy > hi.y || sz < lo.z || sz > hi.z) {
            return false;
        }
    }
    static constexpr Vec3 kDirs[5] = {
        { 0.f, -1.f,  0.f},
        { 1.f,  0.f,  0.f},
        {-1.f,  0.f,  0.f},
        { 0.f,  0.f,  1.f},
        { 0.f,  0.f, -1.f},
    };
    int floorHits = 0, upwardFloorHits = 0;
    int towardHits = 0, awayHits = 0;
    for (const Mat4& sp : *arenaSpawns) {
        for (int di = 0; di < 5; ++di) {
            // Lift downward ray by 0.1 m so spawns sitting flush on a floor still hit it cleanly.
            const Vec3 orig{sp.m[3][0], sp.m[3][1] + (di == 0 ? 0.1f : 0.f), -sp.m[3][2]};
            const Vec3& d = kDirs[di];
            float bestT = 1e30f;
            float bestDn = 0.f;
            float bestNy = 0.f;
            bool hit = false;
            for (const auto& t : tris) {
                const Vec3 &a = pv[t[0]], &b = pv[t[1]], &c = pv[t[2]];
                const Vec3 e1{b.x - a.x, b.y - a.y, b.z - a.z};
                const Vec3 e2{c.x - a.x, c.y - a.y, c.z - a.z};
                const Vec3 h{d.y * e2.z - d.z * e2.y, d.z * e2.x - d.x * e2.z, d.x * e2.y - d.y * e2.x};
                const float det = e1.x * h.x + e1.y * h.y + e1.z * h.z;
                if (std::fabs(det) < 1e-8f) continue;
                const float invDet = 1.f / det;
                const Vec3 s{orig.x - a.x, orig.y - a.y, orig.z - a.z};
                const float u = invDet * (s.x * h.x + s.y * h.y + s.z * h.z);
                if (u < -1e-4f || u > 1.0001f) continue;
                const Vec3 q{s.y * e1.z - s.z * e1.y, s.z * e1.x - s.x * e1.z, s.x * e1.y - s.y * e1.x};
                const float v = invDet * (d.x * q.x + d.y * q.y + d.z * q.z);
                if (v < -1e-4f || u + v > 1.0001f) continue;
                const float dist = invDet * (e2.x * q.x + e2.y * q.y + e2.z * q.z);
                if (dist <= 1e-3f || dist >= bestT) continue;
                const float nx = e1.y * e2.z - e1.z * e2.y;
                const float ny = e1.z * e2.x - e1.x * e2.z;
                const float nz = e1.x * e2.y - e1.y * e2.x;
                const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len < 1e-6f) continue;
                bestT = dist;
                bestDn = (d.x * nx + d.y * ny + d.z * nz) / len;
                bestNy = ny / len;
                hit = true;
            }
            if (hit) {
                if (bestDn < 0.f) ++towardHits;
                else ++awayHits;
                if (di == 0 && std::fabs(bestNy) > 0.7f) {
                    ++floorHits;
                    if (bestNy > 0.7f) ++upwardFloorHits;
                }
            }
        }
    }
    if (floorHits > 0 && upwardFloorHits == floorHits) return false;
    return awayHits > towardHits;
}

// Returns true only when `o.mesh.normals[fi][0]` is actually in the same coordinate space and
// consistent winding sign as the transformed triangle geometry (>80% of valid faces share the
// same collinear sign, |dot(unit_rawN, unit_gmfN)| > 0.9).
// Rejects both:
//  - 3ds Max Z-up-exported normal arrays (e.g. RW 2016 / Grand Slam / League of Champs) whose
//    normals are rotated 90 deg around X and would otherwise flip steeply angled side walls inside-out.
//  - Mixed-sign / axis-mirrored normal arrays (e.g. RW2004 lt_rwarena/rwarena3.gmf and
//    rwarena3sumo.gmf, where X/Y agree with raw winding while Z is inverted) that would otherwise
//    flip every Z-facing North/South perimeter wall panel inside-out into Jolt backfaces.
inline bool meshFaceNormalsCollinear(const GmfObject& o, const Mat4& w, const std::vector<Vec3>& pv) {
    if (o.mesh.normals.empty() || o.mesh.faces.empty()) return false;
    int posCollinear = 0, negCollinear = 0, nonCollinear = 0;
    const size_t n = std::min(o.mesh.faces.size(), o.mesh.normals.size());
    for (size_t fi = 0; fi < n; ++fi) {
        const auto& f = o.mesh.faces[fi];
        const std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
        const std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
        const std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
        if (i0 >= pv.size() || i1 >= pv.size() || i2 >= pv.size()) continue;
        const Vec3 &a = pv[i0], &b = pv[i1], &c = pv[i2];
        const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
        const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
        const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        const float cLen = std::sqrt(cx * cx + cy * cy + cz * cz);
        if (cLen < 1e-6f) continue;
        const Vec3& fn0 = o.mesh.normals[fi][0];
        const Vec3 fn{
            fn0.x * w.m[0][0] + fn0.y * w.m[1][0] + fn0.z * w.m[2][0],
            fn0.x * w.m[0][1] + fn0.y * w.m[1][1] + fn0.z * w.m[2][1],
            -(fn0.x * w.m[0][2] + fn0.y * w.m[1][2] + fn0.z * w.m[2][2]),
        };
        const float fLen = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
        if (fLen < 1e-6f) continue;
        const float dotVal = (cx * fn.x + cy * fn.y + cz * fn.z) / (cLen * fLen);
        if (dotVal > 0.9f) ++posCollinear;
        else if (dotVal < -0.9f) ++negCollinear;
        else ++nonCollinear;
    }
    const int dominant = std::max(posCollinear, negCollinear);
    const int minor = std::min(posCollinear, negCollinear);
    if (!(dominant > 0 && dominant > (minor + nonCollinear) * 4)) return false;
    // Never let mixed-sign exported normals flip individual faces inward on an already-closed,
    // consistently oriented 2-manifold solid (e.g. RW Series 1 robotwars1.gmf fencecorner hazards,
    // whose front wall exports inverted [0,0,-1] normals on a watertight outward-wound frustum).
    if (minor > 0) {
        std::unordered_map<std::uint64_t, int> edgeDirs;
        edgeDirs.reserve(o.mesh.faces.size() * 3);
        bool closedConsistent = true;
        for (const auto& f : o.mesh.faces) {
            if (f[0] < 0 || f[1] < 0 || f[2] < 0) { closedConsistent = false; break; }
            const std::uint32_t tri[3] = {
                static_cast<std::uint32_t>(f[0]),
                static_cast<std::uint32_t>(f[1]),
                static_cast<std::uint32_t>(f[2]),
            };
            for (int e = 0; e < 3; ++e) {
                const std::uint32_t a = tri[e], b = tri[(e + 1) % 3];
                if (a == b) { closedConsistent = false; break; }
                const std::uint32_t lo = std::min(a, b), hi = std::max(a, b);
                const std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32) | hi;
                const int bit = (a < b) ? 1 : 2;
                int& mask = edgeDirs[key];
                if ((mask & bit) != 0) { closedConsistent = false; break; }
                mask |= bit;
            }
            if (!closedConsistent) break;
        }
        if (closedConsistent && !edgeDirs.empty()) {
            for (const auto& kv : edgeDirs) {
                if (kv.second != 3) { closedConsistent = false; break; }
            }
            if (closedConsistent) return false;
        }
    }
    return true;
}

}  // namespace ra2::sim
