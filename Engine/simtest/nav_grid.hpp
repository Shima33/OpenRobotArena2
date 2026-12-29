#pragma once
// Jolt-baked 2.5D multi-layer navigation grid with asymmetric climb/drop limits, ramp-centerline clearance bias,
// 3D SmartZone hazard stamping (+ optional .map hazard overlay), and 2.5D A* + string-pulling.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace botai {

struct NavPoint {
    float x = 0.f, y = 0.f, z = 0.f;
};

struct RumbleSpawnPass {
    float minSpacing = 2.50f;
    float flatRadius = 1.50f;
};

// Multi-pass rumble spawn spacing & wall-clearance parameters from the user's Clearance Radius.
// <= 1.5m keeps the classic 3-pass dense packing; > 1.5m enforces full wall clearance and scales
// inter-bot spacing so oversized bots (e.g. NAR AI) neither clip walls nor spawn inside each other.
inline std::vector<RumbleSpawnPass> buildRumbleSpawnPasses(float clearanceRadius) {
    const float r = std::clamp(clearanceRadius, 0.5f, 10.0f);
    if (r <= 1.50f + 1e-4f) {
        return {
            {2.50f, r},
            {2.15f, std::max(1.15f, r * 0.85f)},
            {1.85f, std::max(1.00f, r * 0.72f)},
        };
    }
    return {
        {std::max(2.50f, r * 2.00f), r},
        {std::max(2.15f, r * 1.65f), r},
    };
}

struct HazardBox3D {
    float minX = 0.f, minY = 0.f, minZ = 0.f;
    float maxX = 0.f, maxY = 0.f, maxZ = 0.f;
};

struct NavHit {
    float y = 0.f;
    float normalY = 1.f;
    float nx = 0.f;
    float nz = 0.f;
};

struct NavNode {
    int col = 0, row = 0;
    float x = 0.f, y = 0.f, z = 0.f;
    float normalY = 1.f;
    float nx = 0.f;
    float nz = 0.f;
    int nbr[8] = {-1, -1, -1, -1, -1, -1, -1, -1};  // 0:N(+Z) 1:E(+X) 2:S(-Z) 3:W(-X) 4:NE 5:SE 6:SW 7:NW
    bool hazard = false;
    bool sloped = false;
    int clearance = 0;
    bool reachable = false;
};

class NavGrid {
public:
    static constexpr float kDefaultCellSize = 0.75f;
    static constexpr float kMinWalkableNy = 0.65f;
    static constexpr float kMinHeadroom = 0.70f;
    static constexpr float kLayerMergeY = 0.25f;
    static constexpr float kMaxClimb = 0.32f;      // cardinal max upward step (~23 deg; handles clawtop 0.27m grates & ramps)
    static constexpr float kMaxClimbDiag = 0.42f;  // diagonal max upward step
    static constexpr float kMaxDrop = 0.60f;       // ~2x climbable height; deeper ledges are impassable cliffs

    struct DynamicObstacle {
        float x = 0.f, y = 0.f, z = 0.f;
        float radius = 1.0f;
    };

    std::vector<NavNode> nodes;
    std::vector<std::vector<int>> colsByCell;
    std::vector<float> dynPenalty;
    std::vector<std::uint32_t> dynGen;
    std::uint32_t curDynGen = 0;
    bool hasDynObstacles = false;
    int cols = 0, rows = 0;
    float cellSize = kDefaultCellSize;
    float originX = 0.f, originZ = 0.f;
    int multiLayerCols = 0, slopedNodes = 0, hazardNodes = 0;

    bool empty() const { return nodes.empty(); }

    void clear() {
        nodes.clear();
        colsByCell.clear();
        dynPenalty.clear();
        dynGen.clear();
        curDynGen = 0;
        hasDynObstacles = false;
        cols = rows = 0;
        multiLayerCols = slopedNodes = hazardNodes = 0;
    }

    float nodeDynPenalty(int idx) const {
        return (hasDynObstacles && idx >= 0 && idx < static_cast<int>(dynGen.size()) && dynGen[idx] == curDynGen)
                   ? dynPenalty[idx]
                   : 0.f;
    }

    void clearDynamicObstacles() {
        hasDynObstacles = false;
        if (++curDynGen == 0) {
            std::fill(dynGen.begin(), dynGen.end(), 0);
            curDynGen = 1;
        }
    }

    // Stamps temporary dead-robot obstacles into the generation-indexed cost overlay.
    void stampDynamicObstacles(const std::vector<DynamicObstacle>& obs, float selfClearance = 0.65f) {
        if (nodes.empty() || obs.empty()) {
            clearDynamicObstacles();
            return;
        }
        if (dynPenalty.size() != nodes.size()) dynPenalty.assign(nodes.size(), 0.f);
        if (dynGen.size() != nodes.size()) dynGen.assign(nodes.size(), 0);
        if (++curDynGen == 0) {
            std::fill(dynGen.begin(), dynGen.end(), 0);
            curDynGen = 1;
        }
        hasDynObstacles = true;

        // Keep strictly below hazard penalty (30.0f) so bots never drive into hazards to dodge wrecks.
        constexpr float kCorePenalty = 22.0f;
        constexpr float kHaloPenalty = 7.0f;
        constexpr float kMaxStackPenalty = 26.0f;
        constexpr float kLayerDy = 1.10f;

        for (const DynamicObstacle& ob : obs) {
            const float coreR = std::clamp(ob.radius, 0.5f, 2.5f) + selfClearance;
            const float haloR = coreR + cellSize;
            const int c0 = std::clamp(static_cast<int>(std::floor((ob.x - haloR - originX) / cellSize)), 0, cols - 1);
            const int c1 = std::clamp(static_cast<int>(std::floor((ob.x + haloR - originX) / cellSize)), 0, cols - 1);
            const int r0 = std::clamp(static_cast<int>(std::floor((ob.z - haloR - originZ) / cellSize)), 0, rows - 1);
            const int r1 = std::clamp(static_cast<int>(std::floor((ob.z + haloR - originZ) / cellSize)), 0, rows - 1);
            for (int r = r0; r <= r1; ++r) {
                for (int c = c0; c <= c1; ++c) {
                    for (int idx : colsByCell[cellIndex(c, r)]) {
                        const NavNode& nd = nodes[idx];
                        if (!nd.reachable || std::fabs(nd.y - ob.y) > kLayerDy) continue;
                        const float d = std::hypot(nd.x - ob.x, nd.z - ob.z);
                        if (d > haloR) continue;
                        const float pen = (d <= coreR) ? kCorePenalty : kHaloPenalty;
                        if (dynGen[idx] != curDynGen) {
                            dynGen[idx] = curDynGen;
                            dynPenalty[idx] = pen;
                        } else {
                            dynPenalty[idx] = std::min(kMaxStackPenalty,
                                                       std::max(dynPenalty[idx], pen) + (d <= coreR ? 2.0f : 0.f));
                        }
                    }
                }
            }
        }
    }

    // Optional `<arena>.map` hazard overlay: parses `!!` cells into physics/draw XZ coordinates (z_draw = -z_ra2).
    static std::vector<std::pair<float, float>> loadMapHazardCells(const std::string& gmfPath) {
        std::vector<std::pair<float, float>> out;
        if (gmfPath.size() < 4) return out;
        std::string mapPath = gmfPath;
        const size_t dot = mapPath.find_last_of('.');
        if (dot == std::string::npos) return out;
        mapPath.replace(dot, mapPath.size() - dot, ".map");
        std::ifstream f(mapPath);
        if (!f) return out;

        std::string line, extLine, resLine, altLine;
        if (!std::getline(f, line) || !std::getline(f, extLine) || !std::getline(f, resLine) || !std::getline(f, altLine))
            return out;
        for (char& c : extLine)
            if (c == '(' || c == ')' || c == ',') c = ' ';
        float ext[4] = {};
        std::istringstream es(extLine);
        if (!(es >> ext[0] >> ext[1] >> ext[2] >> ext[3])) return out;
        const float res = std::max(0.1f, static_cast<float>(std::atof(resLine.c_str())));

        float zRa2 = ext[1];
        while (std::getline(f, line)) {
            std::istringstream rs(line);
            std::string tok;
            float x = ext[0];
            while (rs >> tok) {
                if (tok == "!!") out.emplace_back(x + res * 0.5f, -(zRa2 - res * 0.5f));
                x += res;
            }
            zRa2 -= res;
        }
        return out;
    }

    template <typename RayAllFn, typename RayWallFn>
    void build(float minX, float maxX, float minY, float maxY, float minZ, float maxZ, float deathY,
               const std::vector<NavPoint>& spawns, const std::vector<HazardBox3D>& hazards3D,
               const std::vector<std::pair<float, float>>& mapHazardXZ, RayAllFn&& rayAllFn,
               RayWallFn&& rayWallFn) {
        clear();
        const float spanX = std::max(1.f, maxX - minX);
        const float spanZ = std::max(1.f, maxZ - minZ);
        cellSize = kDefaultCellSize;
        if (spanX / cellSize > 120.f || spanZ / cellSize > 120.f) cellSize = std::max(spanX, spanZ) / 120.f;
        cols = std::clamp(static_cast<int>(std::ceil(spanX / cellSize)), 1, 120);
        rows = std::clamp(static_cast<int>(std::ceil(spanZ / cellSize)), 1, 120);
        originX = minX;
        originZ = minZ;
        colsByCell.assign(static_cast<size_t>(cols) * rows, {});

        // 1. Multi-layer top-to-bottom raycast sweep per column.
        for (int r = 0; r < rows; ++r) {
            const float wz = originZ + (r + 0.5f) * cellSize;
            for (int c = 0; c < cols; ++c) {
                const float wx = originX + (c + 0.5f) * cellSize;
                std::vector<NavHit> hits = rayAllFn(wx, maxY + 2.f, wz, wx, minY - 2.f, wz);
                std::sort(hits.begin(), hits.end(), [](const NavHit& a, const NavHit& b) { return a.y > b.y; });

                float aboveY = 1e9f;
                float lastFloorY = 1e9f;
                int layerCount = 0;
                for (const NavHit& h : hits) {
                    if (h.normalY >= kMinWalkableNy && h.y >= deathY + 0.1f) {
                        const bool duplicate = std::fabs(lastFloorY - h.y) < kLayerMergeY;
                        if (!duplicate && (aboveY - h.y) >= kMinHeadroom) {
                            NavNode nd;
                            nd.col = c;
                            nd.row = r;
                            nd.x = wx;
                            nd.y = h.y;
                            nd.z = wz;
                            nd.normalY = h.normalY;
                            nd.nx = h.nx;
                            nd.nz = h.nz;
                            nd.sloped = h.normalY < 0.985f;
                            for (const HazardBox3D& hz : hazards3D) {
                                const float wy = h.y + 0.25f;
                                if (wx >= hz.minX - 0.25f && wx <= hz.maxX + 0.25f && wy >= hz.minY - 0.5f &&
                                    wy <= hz.maxY + 0.5f && wz >= hz.minZ - 0.25f && wz <= hz.maxZ + 0.25f) {
                                    nd.hazard = true;
                                    break;
                                }
                            }
                            if (!nd.hazard && !nd.sloped) {
                                for (const auto& mp : mapHazardXZ) {
                                    if (std::fabs(wx - mp.first) <= 0.45f && std::fabs(wz - mp.second) <= 0.45f) {
                                        nd.hazard = true;
                                        break;
                                    }
                                }
                            }
                            const int idx = static_cast<int>(nodes.size());
                            nodes.push_back(nd);
                            colsByCell[cellIndex(c, r)].push_back(idx);
                            lastFloorY = h.y;
                            ++layerCount;
                        }
                    }
                    aboveY = std::min(aboveY, h.y);
                }
                if (layerCount > 1) ++multiLayerCols;
            }
        }
        if (nodes.empty()) return;

        // 2. Connect directed cardinal neighbors (d = 0..3) and barrier-checked diagonal neighbors (d = 4..7).
        static constexpr int kDc[8] = {0, 1, 0, -1, 1, 1, -1, -1};
        static constexpr int kDr[8] = {1, 0, -1, 0, 1, -1, -1, 1};
        static constexpr int kDiagCard1[4] = {1, 1, 3, 3};
        static constexpr int kDiagCard2[4] = {0, 2, 2, 0};
        auto wallBlocked = [&](const NavNode& a, const NavNode& b) {
            const float baseY = std::max(a.y, b.y);
            return rayWallFn(a.x, baseY + 0.16f, a.z, b.x, baseY + 0.16f, b.z) ||
                   rayWallFn(a.x, baseY + 0.35f, a.z, b.x, baseY + 0.35f, b.z) ||
                   rayWallFn(a.x, baseY + 0.55f, a.z, b.x, baseY + 0.55f, b.z);
        };

        for (int idx = 0; idx < static_cast<int>(nodes.size()); ++idx) {
            const NavNode a = nodes[idx];
            for (int d = 0; d < 4; ++d) {
                const int nc = a.col + kDc[d], nr = a.row + kDr[d];
                if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) continue;
                int bestB = -1;
                float bestDiff = 1e9f;
                for (int bi : colsByCell[cellIndex(nc, nr)]) {
                    if (isSideCurbStep(a, nodes[bi])) continue;
                    const float dy = nodes[bi].y - a.y;
                    const float minDy = (a.sloped && !nodes[bi].sloped) ? -kMaxClimb : -kMaxDrop;
                    if (dy >= minDy && dy <= kMaxClimb && std::fabs(dy) < bestDiff) {
                        bestDiff = std::fabs(dy);
                        bestB = bi;
                    }
                }
                if (bestB >= 0 && !wallBlocked(a, nodes[bestB])) nodes[idx].nbr[d] = bestB;
            }
        }
        for (int idx = 0; idx < static_cast<int>(nodes.size()); ++idx) {
            const NavNode a = nodes[idx];
            for (int dd = 0; dd < 4; ++dd) {
                const int d1 = kDiagCard1[dd], d2 = kDiagCard2[dd];
                const int n1 = a.nbr[d1], n2 = a.nbr[d2];
                if (n1 < 0 || n2 < 0) continue;
                const int cand1 = nodes[n1].nbr[d2];
                const int cand2 = nodes[n2].nbr[d1];
                if (cand1 < 0 || cand1 != cand2) continue;
                if (isSideCurbStep(a, nodes[cand1])) continue;
                const float dy = nodes[cand1].y - a.y;
                const float minDy = (a.sloped && !nodes[cand1].sloped) ? -kMaxClimb : -kMaxDrop;
                if (dy < minDy || dy > kMaxClimbDiag) continue;
                if (!wallBlocked(a, nodes[cand1])) nodes[idx].nbr[4 + dd] = cand1;
            }
        }

        // 3. Flood-fill reachability from every spawn point.
        if (spawns.empty()) {
            for (NavNode& nd : nodes) nd.reachable = true;
        } else {
            std::queue<int> q;
            for (const NavPoint& sp : spawns) {
                const int sIdx = findNearestNodeRaw(sp.x, sp.y, sp.z, false);
                if (sIdx >= 0 && !nodes[sIdx].reachable) {
                    nodes[sIdx].reachable = true;
                    q.push(sIdx);
                }
            }
            if (q.empty()) {
                // Fallback if all spawn rays missed close range: seed from the single closest floor node per spawn.
                for (const NavPoint& sp : spawns) {
                    int bestIdx = -1;
                    float bestD = 1e9f;
                    for (int ni = 0; ni < static_cast<int>(nodes.size()); ++ni) {
                        const NavNode& nd = nodes[ni];
                        const float dx = nd.x - sp.x, dy = nd.y - sp.y, dz = nd.z - sp.z;
                        const float d = dx * dx + dz * dz + 4.f * dy * dy;
                        if (d < bestD) { bestD = d; bestIdx = ni; }
                    }
                    if (bestIdx >= 0 && !nodes[bestIdx].reachable) {
                        nodes[bestIdx].reachable = true;
                        q.push(bestIdx);
                    }
                }
            }
            while (!q.empty()) {
                const int cur = q.front();
                q.pop();
                for (int d = 0; d < 8; ++d) {
                    const int nb = nodes[cur].nbr[d];
                    if (nb >= 0 && !nodes[nb].reachable) {
                        nodes[nb].reachable = true;
                        q.push(nb);
                    }
                }
            }
            for (NavNode& nd : nodes) {
                if (!nd.reachable) {
                    for (int d = 0; d < 8; ++d) nd.nbr[d] = -1;
                    continue;
                }
                for (int d = 0; d < 8; ++d)
                    if (nd.nbr[d] >= 0 && !nodes[nd.nbr[d]].reachable) nd.nbr[d] = -1;
            }
        }

        // 4. Multi-source clearance BFS from hazards, walls, cliffs, and drop edges (drives ramp centering).
        auto oppDir = [](int d) { return (d < 4) ? ((d + 2) & 3) : (4 + ((d - 4 + 2) & 3)); };
        std::queue<int> cq;
        for (int idx = 0; idx < static_cast<int>(nodes.size()); ++idx) {
            NavNode& nd = nodes[idx];
            if (!nd.reachable) continue;
            if (nd.sloped) ++slopedNodes;
            if (nd.hazard) ++hazardNodes;
            bool border = nd.hazard;
            if (!border) {
                for (int d = 0; d < 8; ++d) {
                    const int nb = nd.nbr[d];
                    if (nb < 0 || nodes[nb].nbr[oppDir(d)] != idx) {
                        border = true;
                        break;
                    }
                }
            }
            if (border) {
                nd.clearance = 0;
                cq.push(idx);
            } else {
                nd.clearance = 99;
            }
        }
        while (!cq.empty()) {
            const int cur = cq.front();
            cq.pop();
            const int nc = nodes[cur].clearance + 1;
            for (int d = 0; d < 8; ++d) {
                const int nb = nodes[cur].nbr[d];
                if (nb >= 0 && nodes[nb].reachable && nodes[nb].clearance > nc) {
                    nodes[nb].clearance = nc;
                    cq.push(nb);
                }
            }
        }
        dynPenalty.assign(nodes.size(), 0.f);
        dynGen.assign(nodes.size(), 0);
        curDynGen = 0;
        hasDynObstacles = false;
    }

    int findNearestNode(float x, float y, float z) const { return findNearestNodeRaw(x, y, z, true); }

    // Computes a unit XZ direction pointing away from nearby walls/hazards toward higher clearance.
    bool wallEscapeDir(int idx, float& outDx, float& outDz) const {
        if (idx < 0 || idx >= static_cast<int>(nodes.size())) return false;
        const NavNode& cur = nodes[idx];
        int bestClr = cur.clearance;
        float sx = 0.f, sz = 0.f;
        int hits = 0;
        for (int d = 0; d < 8; ++d) {
            const int nb = cur.nbr[d];
            if (nb < 0 || !nodes[nb].reachable || nodes[nb].hazard) continue;
            const int nc = nodes[nb].clearance;
            if (nc > bestClr) {
                bestClr = nc;
                sx = nodes[nb].x - cur.x;
                sz = nodes[nb].z - cur.z;
                hits = 1;
            } else if (nc == bestClr && nc > cur.clearance) {
                sx += nodes[nb].x - cur.x;
                sz += nodes[nb].z - cur.z;
                ++hits;
            }
        }
        if (hits == 0) return false;
        const float len = std::hypot(sx, sz);
        if (len < 1e-4f) return false;
        outDx = sx / len;
        outDz = sz / len;
        return true;
    }

    bool findEscapeTarget(int startIdx, NavPoint& outTarget) const {
        if (startIdx < 0 || startIdx >= static_cast<int>(nodes.size())) return false;
        const int n = static_cast<int>(nodes.size());
        std::vector<int> dist(n, -1);
        std::queue<int> q;
        dist[startIdx] = 0;
        q.push(startIdx);
        int bestIdx = -1;
        int bestDepth = 1e9;
        int bestClr = -1;
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            if (dist[cur] > bestDepth + 1) break;
            if (!nodes[cur].hazard) {
                if (bestIdx < 0 || nodes[cur].clearance > bestClr) {
                    bestIdx = cur;
                    bestDepth = std::min(bestDepth, dist[cur]);
                    bestClr = nodes[cur].clearance;
                    if (bestClr >= 1) break;
                }
                continue;
            }
            for (int d = 0; d < 8; ++d) {
                const int nb = nodes[cur].nbr[d];
                if (nb >= 0 && dist[nb] < 0) {
                    dist[nb] = dist[cur] + 1;
                    q.push(nb);
                }
            }
        }
        if (bestIdx < 0) return false;
        outTarget = {nodes[bestIdx].x, nodes[bestIdx].y, nodes[bestIdx].z};
        return true;
    }

    template <typename ClearFn>
    std::vector<NavPoint> computeRumbleSpawns(const std::vector<NavPoint>& existingSpawns, float minSpacing,
                                              float flatRadius, ClearFn&& isClearFn,
                                              float maxRadius = 48.f) const {
        std::vector<NavPoint> spawns = existingSpawns;
        std::vector<int> cands;
        cands.reserve(nodes.size());
        const bool useRadCap = (maxRadius > 0.f && !existingSpawns.empty());
        float cx = 0.f, cz = 0.f;
        float effMaxR2 = 1e30f;
        if (useRadCap) {
            for (const NavPoint& sp : existingSpawns) { cx += sp.x; cz += sp.z; }
            cx /= static_cast<float>(existingSpawns.size());
            cz /= static_cast<float>(existingSpawns.size());
            float maxExistingR = 0.f;
            for (const NavPoint& sp : existingSpawns) {
                maxExistingR = std::max(maxExistingR, std::hypot(sp.x - cx, sp.z - cz));
            }
            const float effMaxR = (maxExistingR > maxRadius) ? (maxExistingR + 5.f) : maxRadius;
            effMaxR2 = effMaxR * effMaxR;
        }
        constexpr float kMaxFlatDy = 0.15f;
        const int minClr = (flatRadius >= cellSize * 1.4f) ? 2 : 1;
        const int rCells = std::max(1, static_cast<int>(std::ceil(flatRadius / cellSize)));
        for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
            const NavNode& nd = nodes[i];
            if (!nd.reachable || nd.hazard || nd.sloped || nd.clearance < minClr) continue;
            if (useRadCap) {
                const float dx = nd.x - cx, dz = nd.z - cz;
                if (dx * dx + dz * dz > effMaxR2) continue;
            }
            bool patchFlat = true;
            for (int dr = -rCells; dr <= rCells && patchFlat; ++dr) {
                for (int dc = -rCells; dc <= rCells; ++dc) {
                    if (std::hypot(dc * cellSize, dr * cellSize) > flatRadius + 1e-3f) continue;
                    const int nc = nd.col + dc, nr = nd.row + dr;
                    if (nc < 0 || nc >= cols || nr < 0 || nr >= rows) {
                        patchFlat = false;
                        break;
                    }
                    bool foundFlat = false;
                    for (int bi : colsByCell[cellIndex(nc, nr)]) {
                        const NavNode& o = nodes[bi];
                        if (o.reachable && !o.hazard && !o.sloped && std::fabs(o.y - nd.y) <= kMaxFlatDy) {
                            foundFlat = true;
                            break;
                        }
                    }
                    if (!foundFlat) {
                        patchFlat = false;
                        break;
                    }
                }
            }
            if (!patchFlat) continue;
            if (!isClearFn(nd.x, nd.y, nd.z)) continue;
            cands.push_back(i);
        }
        if (cands.empty()) return spawns;

        std::vector<float> minDist2(cands.size(), 1e9f);
        auto updateWith = [&](const NavPoint& sp) {
            for (size_t k = 0; k < cands.size(); ++k) {
                if (minDist2[k] < 0.f) continue;
                const NavNode& nd = nodes[cands[k]];
                if (std::fabs(nd.y - sp.y) >= 1.2f) continue;
                const float dx = nd.x - sp.x, dz = nd.z - sp.z;
                minDist2[k] = std::min(minDist2[k], dx * dx + dz * dz);
            }
        };
        for (const NavPoint& sp : spawns) updateWith(sp);

        const float minD2 = minSpacing * minSpacing;
        while (true) {
            int bestK = -1;
            float bestD2 = -1.f;
            int bestClr = -1;
            for (size_t k = 0; k < cands.size(); ++k) {
                const float d2 = minDist2[k];
                if (d2 < minD2) continue;
                const int clr = nodes[cands[k]].clearance;
                if (d2 > bestD2 + 1e-4f || (std::fabs(d2 - bestD2) <= 1e-4f && clr > bestClr)) {
                    bestK = static_cast<int>(k);
                    bestD2 = d2;
                    bestClr = clr;
                }
            }
            if (bestK < 0) break;
            const NavNode& nd = nodes[cands[bestK]];
            const NavPoint np{nd.x, nd.y, nd.z};
            spawns.push_back(np);
            minDist2[bestK] = -1.f;
            updateWith(np);
        }
        return spawns;
    }

    std::vector<NavPoint> computeRumbleSpawns(const std::vector<NavPoint>& existingSpawns, float minSpacing = 2.50f,
                                              float flatRadius = 1.50f, float maxRadius = 48.f) const {
        return computeRumbleSpawns(existingSpawns, minSpacing, flatRadius, [](float, float, float) { return true; },
                                   maxRadius);
    }

    bool isStraightClear(int startIdx, int goalIdx, int minClearance = 0) const {
        if (startIdx < 0 || goalIdx < 0) return false;
        if (startIdx == goalIdx) return !nodes[startIdx].hazard;
        const NavNode& sg = nodes[startIdx];
        const NavNode& gg = nodes[goalIdx];
        if (sg.hazard || gg.hazard) return false;
        if (sg.col == gg.col && sg.row == gg.row) return false;  // same column, different height layer

        const float sx = sg.x, sz = sg.z, gx = gg.x, gz = gg.z;
        const float segX = gx - sx, segZ = gz - sz;
        const float segLen = std::hypot(segX, segZ);
        if (segLen < 1e-4f) return startIdx == goalIdx;

        int cur = startIdx;
        for (int iter = 0; iter < 256; ++iter) {
            if (cur == goalIdx) return true;
            const float curDist = std::hypot(gx - nodes[cur].x, gz - nodes[cur].z);
            int bestN = -1;
            float bestScore = 1e9f;
            for (int d = 0; d < 8; ++d) {
                const int nb = nodes[cur].nbr[d];
                if (nb < 0 || nodes[nb].hazard) continue;
                if (nb != goalIdx && nodeDynPenalty(nb) > 0.f) continue;
                if (nb != goalIdx) {
                    const int req = nodes[nb].sloped ? std::max(minClearance, 2) : minClearance;
                    if (nodes[nb].clearance < req) continue;
                }
                const float ndist = std::hypot(gx - nodes[nb].x, gz - nodes[nb].z);
                if (ndist >= curDist - 1e-3f) continue;
                // Perpendicular deviation from line start->goal
                const float px = nodes[nb].x - sx, pz = nodes[nb].z - sz;
                const float perp = std::fabs(px * segZ - pz * segX) / segLen;
                if (perp > cellSize * 0.9f) continue;
                const float score = perp + ndist * 0.05f;
                if (score < bestScore) { bestScore = score; bestN = nb; }
            }
            if (bestN < 0) return false;
            cur = bestN;
        }
        return false;
    }

    struct AStarScratch {
        struct QItem {
            float f;
            int idx;
            bool operator>(const QItem& o) const { return f > o.f; }
        };
        std::vector<float> gScore;
        std::vector<int> parent;
        std::vector<std::uint32_t> closedGen, seenGen;
        std::uint32_t gen = 0;
        std::vector<int> rawPath;
        std::vector<QItem> heap;
    };

    std::vector<NavPoint> findPath(float sx, float sy, float sz, float gx, float gy, float gz, AStarScratch& sc,
                                   int preferredClearance = 1) const {
        std::vector<NavPoint> out;
        const int startIdx = findNearestNode(sx, sy, sz);
        const int goalIdx = findNearestNode(gx, gy, gz);
        if (startIdx < 0 || goalIdx < 0 || startIdx == goalIdx) return out;

        const size_t n = nodes.size();
        if (sc.gScore.size() != n) {
            sc.gScore.assign(n, 1e9f);
            sc.parent.assign(n, -1);
            sc.closedGen.assign(n, 0);
            sc.seenGen.assign(n, 0);
            sc.gen = 0;
        }
        if (++sc.gen == 0) {
            std::fill(sc.closedGen.begin(), sc.closedGen.end(), 0);
            std::fill(sc.seenGen.begin(), sc.seenGen.end(), 0);
            sc.gen = 1;
        }
        const std::uint32_t gen = sc.gen;
        sc.heap.clear();
        auto heur = [&](int idx) {
            const float dx = nodes[idx].x - nodes[goalIdx].x;
            const float dy = nodes[idx].y - nodes[goalIdx].y;
            const float dz = nodes[idx].z - nodes[goalIdx].z;
            return std::sqrt(dx * dx + dz * dz + dy * dy);
        };
        sc.seenGen[startIdx] = gen;
        sc.gScore[startIdx] = 0.f;
        sc.parent[startIdx] = -1;
        sc.heap.push_back({heur(startIdx), startIdx});

        bool found = false;
        while (!sc.heap.empty()) {
            std::pop_heap(sc.heap.begin(), sc.heap.end(), std::greater<AStarScratch::QItem>{});
            const int cur = sc.heap.back().idx;
            sc.heap.pop_back();
            if (sc.closedGen[cur] == gen) continue;
            sc.closedGen[cur] = gen;
            if (cur == goalIdx) { found = true; break; }
            for (int d = 0; d < 8; ++d) {
                const int nb = nodes[cur].nbr[d];
                if (nb < 0 || sc.closedGen[nb] == gen) continue;
                const NavNode& bn = nodes[nb];
                const float stepDist = (d < 4 ? 1.f : 1.4142135f) * cellSize;
                const float dy = bn.y - nodes[cur].y;
                float penalty = 0.f;
                if (bn.hazard) penalty += 30.f;
                const float dp = nodeDynPenalty(nb);
                if (dp > 0.f) penalty += dp;
                if (bn.clearance == 0) penalty += bn.sloped ? 18.0f : 6.0f;
                else if (bn.clearance == 1) penalty += bn.sloped ? 4.5f : 1.25f;
                else if (bn.clearance == 2 && bn.sloped) penalty += 0.6f;
                if (preferredClearance > 1 && bn.clearance < preferredClearance) {
                    penalty += static_cast<float>(preferredClearance - bn.clearance) * 2.75f;
                }
                if (dy > 0.05f) penalty += dy * 0.1f;
                const float ng = sc.gScore[cur] + stepDist + penalty;
                if (sc.seenGen[nb] != gen || ng < sc.gScore[nb]) {
                    sc.seenGen[nb] = gen;
                    sc.gScore[nb] = ng;
                    sc.parent[nb] = cur;
                    sc.heap.push_back({ng + heur(nb), nb});
                    std::push_heap(sc.heap.begin(), sc.heap.end(), std::greater<AStarScratch::QItem>{});
                }
            }
        }
        if (!found) return out;

        sc.rawPath.clear();
        for (int v = goalIdx; v >= 0; v = sc.parent[v]) sc.rawPath.push_back(v);
        std::reverse(sc.rawPath.begin(), sc.rawPath.end());

        // String-pull open runs while preserving centerline clearance through ramps/narrows.
        size_t i = 0;
        while (i + 1 < sc.rawPath.size()) {
            size_t furthest = i + 1;
            const int ci = nodes[sc.rawPath[i]].clearance;
            for (size_t j = i + 2; j < sc.rawPath.size(); ++j) {
                if (nodes[sc.rawPath[i]].sloped != nodes[sc.rawPath[j]].sloped) break;
                const int reqClr = std::min({ci, nodes[sc.rawPath[j]].clearance, std::max(2, preferredClearance)});
                if (isStraightClear(sc.rawPath[i], sc.rawPath[j], reqClr)) furthest = j;
                else break;
            }
            const NavNode& wn = nodes[sc.rawPath[furthest]];
            out.push_back({wn.x, wn.y, wn.z});
            i = furthest;
        }
        return out;
    }

    std::vector<NavPoint> findPath(float sx, float sy, float sz, float gx, float gy, float gz,
                                   int preferredClearance = 1) const {
        thread_local AStarScratch sc;
        return findPath(sx, sy, sz, gx, gy, gz, sc, preferredClearance);
    }

private:
    static bool isSideCurbStep(const NavNode& a, const NavNode& b) {
        if (a.sloped == b.sloped) return false;
        const float dy = b.y - a.y;
        if (std::fabs(dy) <= 0.05f) return false;
        const NavNode& sn = a.sloped ? a : b;
        const float nLen = std::hypot(sn.nx, sn.nz);
        if (nLen < 0.10f) return false;
        const float dx = b.x - a.x, dz = b.z - a.z;
        const float dLen = std::hypot(dx, dz);
        if (dLen < 1e-4f) return false;
        const float dot = (dx * sn.nx + dz * sn.nz) / (dLen * nLen);
        return (dy > 0.f) ? (dot > -0.50f) : (dot < 0.50f);
    }

    size_t cellIndex(int c, int r) const { return static_cast<size_t>(r) * cols + c; }

    int findNearestNodeRaw(float x, float y, float z, bool reachableOnly) const {
        if (nodes.empty() || cols <= 0 || rows <= 0) return -1;
        const int c0 = std::clamp(static_cast<int>((x - originX) / cellSize), 0, cols - 1);
        const int r0 = std::clamp(static_cast<int>((z - originZ) / cellSize), 0, rows - 1);
        int best = -1;
        float bestD2 = 1e9f;
        for (int dr = -2; dr <= 2; ++dr) {
            const int r = r0 + dr;
            if (r < 0 || r >= rows) continue;
            for (int dc = -2; dc <= 2; ++dc) {
                const int c = c0 + dc;
                if (c < 0 || c >= cols) continue;
                for (int idx : colsByCell[cellIndex(c, r)]) {
                    const NavNode& nd = nodes[idx];
                    if (reachableOnly && !nd.reachable) continue;
                    const float dx = nd.x - x, dy = nd.y - y, dz = nd.z - z;
                    const float d2 = dx * dx + dz * dz + 6.25f * dy * dy;
                    if (d2 < bestD2) { bestD2 = d2; best = idx; }
                }
            }
        }
        if (best >= 0) return best;
        for (int idx = 0; idx < static_cast<int>(nodes.size()); ++idx) {
            const NavNode& nd = nodes[idx];
            if (reachableOnly && !nd.reachable) continue;
            const float dx = nd.x - x, dy = nd.y - y, dz = nd.z - z;
            const float d2 = dx * dx + dz * dz + 6.25f * dy * dy;
            if (d2 < bestD2) { bestD2 = d2; best = idx; }
        }
        return best;
    }
};

}  // namespace botai
