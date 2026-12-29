#include "game/chassis_builder.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <sstream>

#include "formats/cfz.hpp"

namespace ra2::chassis {
namespace {

constexpr float kPi = 3.14159265358979323846f;

double signedAreaXZ(const std::vector<BotPoint2>& pts) {
    double a2 = 0.0;
    const size_t n = pts.size();
    for (size_t i = 0; i < n; ++i) {
        const Vec3 p = bpToWorld(pts[i], 0.f);
        const Vec3 q = bpToWorld(pts[(i + 1) % n], 0.f);
        a2 += static_cast<double>(p.x) * q.z - static_cast<double>(q.x) * p.z;
    }
    return 0.5 * a2;
}

double signedAreaBp(const std::vector<BotPoint2>& pts) {
    double a2 = 0.0;
    const size_t n = pts.size();
    for (size_t i = 0; i < n; ++i) {
        const BotPoint2& p = pts[i];
        const BotPoint2& q = pts[(i + 1) % n];
        a2 += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
    }
    return 0.5 * a2;
}

double cross2(const BotPoint2& a, const BotPoint2& b, const BotPoint2& c) {
    return static_cast<double>(b.x - a.x) * (c.y - a.y) - static_cast<double>(b.y - a.y) * (c.x - a.x);
}

bool segmentsIntersectProper(const BotPoint2& a, const BotPoint2& b,
                             const BotPoint2& c, const BotPoint2& d) {
    const double d1 = cross2(a, b, c);
    const double d2 = cross2(a, b, d);
    const double d3 = cross2(c, d, a);
    const double d4 = cross2(c, d, b);
    const double eps = 1e-4;
    return ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) &&
           ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps));
}

float distPointToSegment(const BotPoint2& p, const BotPoint2& a, const BotPoint2& b) {
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const float l2 = dx * dx + dy * dy;
    if (l2 < 1e-6f) return std::hypot(p.x - a.x, p.y - a.y);
    const float t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.f, 1.f);
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

constexpr float kClearanceTolBp = kMinPointClearanceBp - 0.5f;
constexpr const char* kMsgTooClose = "Points should not be too close to other points or lines";
constexpr const char* kMsgCross = "Outline lines cannot cross";
constexpr const char* kMsgMaxPts = "Maximum of 15 points reached";
constexpr const char* kMsgSideBend = "Can't move that point because it will bend one side too much";

bool pointInTri2(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    auto s = [](const Vec3& p1, const Vec3& p2, const Vec3& p3) {
        return (p1.x - p3.x) * (p2.z - p3.z) - (p2.x - p3.x) * (p1.z - p3.z);
    };
    const float d1 = s(p, a, b);
    const float d2 = s(p, b, c);
    const float d3 = s(p, c, a);
    return !((d1 < -1e-6f || d2 < -1e-6f || d3 < -1e-6f) &&
             (d1 > 1e-6f || d2 > 1e-6f || d3 > 1e-6f));
}

std::vector<std::array<int, 3>> earClipCapXZ(const std::vector<Vec3>& pts) {
    std::vector<std::array<int, 3>> tris;
    const size_t n = pts.size();
    if (n < 3) return tris;
    std::vector<int> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    double area2 = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Vec3& p = pts[i];
        const Vec3& q = pts[(i + 1) % n];
        area2 += static_cast<double>(p.x) * q.z - static_cast<double>(q.x) * p.z;
    }
    if (area2 < 0.0) std::reverse(idx.begin(), idx.end());

    int guard = 0;
    while (idx.size() > 3 && guard++ < 512) {
        bool clipped = false;
        const size_t m = idx.size();
        for (size_t i = 0; i < m; ++i) {
            const int ia = idx[(i + m - 1) % m];
            const int ib = idx[i];
            const int ic = idx[(i + 1) % m];
            const Vec3& a = pts[ia];
            const Vec3& b = pts[ib];
            const Vec3& c = pts[ic];
            const float cr = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
            if (cr <= 1e-7f) continue;
            bool inside = false;
            for (size_t j = 0; j < m; ++j) {
                const int ij = idx[j];
                if (ij == ia || ij == ib || ij == ic) continue;
                if (pointInTri2(pts[ij], a, b, c)) {
                    inside = true;
                    break;
                }
            }
            if (inside) continue;
            tris.push_back({ia, ib, ic});
            idx.erase(idx.begin() + static_cast<ptrdiff_t>(i));
            clipped = true;
            break;
        }
        if (!clipped) {
            // Fallback fan for nearly collinear/degenerate inputs.
            for (size_t k = 1; k + 1 < idx.size(); ++k) tris.push_back({idx[0], idx[k], idx[k + 1]});
            return tris;
        }
    }
    if (idx.size() == 3) tris.push_back({idx[0], idx[1], idx[2]});
    return tris;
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
    const float len = std::sqrt(dot3(v, v));
    return len > 1e-6f ? Vec3{v.x / len, v.y / len, v.z / len} : Vec3{0.f, 1.f, 0.f};
}

// Enforces RA2 .bot RAW winding convention: dot(cross(p1 - p0, p2 - p0), normal) > 0.
void ensureBotRawWinding(const BotMesh& m, int& i0, int& i1, int& i2, const Vec3& expectedNormal) {
    const Vec3 c = cross3(sub3(m.points[i1], m.points[i0]), sub3(m.points[i2], m.points[i0]));
    if (dot3(c, expectedNormal) < 0.f) std::swap(i1, i2);
}

struct Island2D {
    std::vector<BotPoint2> localPts;  // local meters (origin at bbox min)
    float w = 0.f, h = 0.f;
    std::vector<int> vertIndices;     // matches localPts order
    float placeX = 0.f, placeY = 0.f;
};

}  // namespace

std::vector<BotPoint2> makeRectangleOutline(float lengthBp, float widthBp) {
    const float len = std::clamp(lengthBp, kMinSpanBp, kMaxSpanBp);
    const float wid = std::clamp(widthBp, kMinSpanBp, kMaxSpanBp);
    const float x0 = std::clamp(std::round(kBpCenter - wid * 0.5f), kBpMin, kBpMax);
    const float x1 = std::clamp(std::round(kBpCenter + wid * 0.5f), kBpMin, kBpMax);
    const float y0 = std::clamp(std::round(kBpCenter - len * 0.5f), kBpMin, kBpMax);
    const float y1 = std::clamp(std::round(kBpCenter + len * 0.5f), kBpMin, kBpMax);
    return {
        {x0, y0},
        {x1, y0},
        {x1, y1},
        {x0, y1},
    };
}

std::vector<BotPoint2> makeCircleOutline(float radiusBp, int segments) {
    const float r = std::clamp(radiusBp, kMinCircleRadiusBp, kMaxCircleRadiusBp);
    const float t = (r - kMinCircleRadiusBp) / (kMaxCircleRadiusBp - kMinCircleRadiusBp);
    const int n = (segments <= 0)
        ? std::clamp(static_cast<int>(std::lround(kMinCircleSegments + t * (kMaxCircleSegments - kMinCircleSegments))),
                     kMinCircleSegments, kMaxCircleSegments)
        : std::clamp(segments, 3, kMaxOutlineVerts);
    std::vector<BotPoint2> pts;
    pts.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        const float a = kPi + (2.f * kPi * static_cast<float>(i)) / static_cast<float>(n);
        pts.push_back({
            std::clamp(std::round(kBpCenter + r * std::cos(a)), kBpMin, kBpMax),
            std::clamp(std::round(kBpCenter + r * std::sin(a)), kBpMin, kBpMax),
        });
    }
    return pts;
}

bool validateOutline(const std::vector<BotPoint2>& pts, std::string* outReason) {
    const size_t n = pts.size();
    if (n < 3) {
        if (outReason) *outReason = "Need at least 3 points";
        return false;
    }
    if (static_cast<int>(n) > kMaxOutlineVerts) {
        if (outReason) *outReason = kMsgMaxPts;
        return false;
    }
    // Check proper segment intersections first.
    for (size_t i = 0; i < n; ++i) {
        const BotPoint2& a = pts[i];
        const BotPoint2& b = pts[(i + 1) % n];
        for (size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue;
            const BotPoint2& c = pts[j];
            const BotPoint2& d = pts[(j + 1) % n];
            if (segmentsIntersectProper(a, b, c, d)) {
                if (outReason) *outReason = kMsgCross;
                return false;
            }
        }
    }
    // Check vertex-to-vertex clearance (matches stock RA2 / wedgebot 100 bp minimum).
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            if (std::hypot(pts[j].x - pts[i].x, pts[j].y - pts[i].y) < kClearanceTolBp) {
                if (outReason) *outReason = kMsgTooClose;
                return false;
            }
        }
    }
    // Check vertex-to-non-adjacent-edge clearance.
    for (size_t i = 0; i < n; ++i) {
        const size_t iNext = (i + 1) % n;
        const BotPoint2& a = pts[i];
        const BotPoint2& b = pts[iNext];
        for (size_t k = 0; k < n; ++k) {
            if (k == i || k == iNext) continue;
            if (distPointToSegment(pts[k], a, b) < kClearanceTolBp) {
                if (outReason) *outReason = kMsgTooClose;
                return false;
            }
        }
    }
    float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
    for (size_t i = 0; i < n; ++i) {
        minX = std::min(minX, pts[i].x);
        maxX = std::max(maxX, pts[i].x);
        minY = std::min(minY, pts[i].y);
        maxY = std::max(maxY, pts[i].y);
    }
    if (std::max(maxX - minX, maxY - minY) < kMinSpanBp - 1.f) {
        if (outReason) *outReason = "Outline is too small";
        return false;
    }
    if (std::fabs(signedAreaBp(pts)) < kMinOutlineAreaBp2) {
        if (outReason) *outReason = "Outline is too small";
        return false;
    }
    return true;
}

bool validateOutlinePair(const std::vector<BotPoint2>& bottomBp,
                         const std::vector<BotPoint2>& topBp,
                         std::string* outReason) {
    if (bottomBp.size() < 3 || bottomBp.size() != topBp.size()) {
        if (outReason) *outReason = "Baseplate and topplate must match with >= 3 points";
        return false;
    }
    if (!validateOutline(bottomBp, outReason)) return false;
    if (!validateOutline(topBp, outReason)) return false;
    if (signedAreaBp(bottomBp) * signedAreaBp(topBp) <= 0.0) {
        if (outReason) *outReason = "Top outline cannot invert";
        return false;
    }
    // Enforce stock RA2 side-wall bend limit (Image 2: 26.6 deg valid, 30.3 deg blocked) + 3D quad-fold guard.
    const float cosMaxBend = std::cos(kMaxSideEdgeBendDeg * (kPi / 180.f)) - 1e-4f;
    const size_t n = bottomBp.size();
    for (size_t i = 0; i < n; ++i) {
        const size_t j = (i + 1) % n;
        const float bdx = bottomBp[j].x - bottomBp[i].x;
        const float bdy = bottomBp[j].y - bottomBp[i].y;
        const float tdx = topBp[j].x - topBp[i].x;
        const float tdy = topBp[j].y - topBp[i].y;
        const float bl = std::hypot(bdx, bdy);
        const float tl = std::hypot(tdx, tdy);
        if (bl > 1e-4f && tl > 1e-4f) {
            const float cosAng = (bdx * tdx + bdy * tdy) / (bl * tl);
            if (cosAng < cosMaxBend) {
                if (outReason) *outReason = kMsgSideBend;
                return false;
            }
        }
        const Vec3 b0 = bpToWorld(bottomBp[i], 0.f);
        const Vec3 b1 = bpToWorld(bottomBp[j], 0.f);
        const Vec3 t0 = bpToWorld(topBp[i], kMinHeightM);
        const Vec3 t1 = bpToWorld(topBp[j], kMinHeightM);
        const Vec3 n1 = norm3(cross3(sub3(b1, b0), sub3(t1, b0)));
        const Vec3 n2 = norm3(cross3(sub3(t1, b0), sub3(t0, b0)));
        if (dot3(n1, n2) <= 0.10f) {
            if (outReason) *outReason = kMsgSideBend;
            return false;
        }
    }
    return true;
}

bool canPlaceFreeformPoint(const std::vector<BotPoint2>& pts,
                           const BotPoint2& cand,
                           std::string* outReason) {
    const size_t n = pts.size();
    if (static_cast<int>(n) >= kMaxOutlineVerts) {
        if (outReason) *outReason = kMsgMaxPts;
        return false;
    }
    if (n == 0) return true;

    // Check candidate distance to every existing point.
    for (size_t i = 0; i < n; ++i) {
        if (std::hypot(cand.x - pts[i].x, cand.y - pts[i].y) < kClearanceTolBp) {
            if (outReason) *outReason = kMsgTooClose;
            return false;
        }
    }
    // Check candidate distance to every existing open segment.
    for (size_t i = 0; i + 1 < n; ++i) {
        if (distPointToSegment(cand, pts[i], pts[i + 1]) < kClearanceTolBp) {
            if (outReason) *outReason = kMsgTooClose;
            return false;
        }
    }
    // Check proposed closing segment (pts.back(), cand) doesn't cross earlier segments.
    const BotPoint2& last = pts.back();
    if (n >= 3) {
        for (size_t i = 0; i + 2 < n; ++i) {
            if (segmentsIntersectProper(last, cand, pts[i], pts[i + 1])) {
                if (outReason) *outReason = kMsgCross;
                return false;
            }
        }
    }
    // Check earlier vertices are not too close to the proposed segment.
    for (size_t i = 0; i + 1 < n; ++i) {
        if (distPointToSegment(pts[i], last, cand) < kClearanceTolBp) {
            if (outReason) *outReason = kMsgTooClose;
            return false;
        }
    }
    return true;
}

bool canCloseFreeformOutline(const std::vector<BotPoint2>& pts, std::string* outReason) {
    if (pts.size() < 3) {
        if (outReason) *outReason = "Need at least 3 points";
        return false;
    }
    return validateOutline(pts, outReason);
}

BotPoint2 clampDragPoint(const std::vector<BotPoint2>& poly,
                         int vertIdx,
                         const BotPoint2& target,
                         bool snap,
                         const std::vector<BotPoint2>* pairedBottomForStep2,
                         bool& outBlocked,
                         std::string* outReason) {
    outBlocked = false;
    if (vertIdx < 0 || vertIdx >= static_cast<int>(poly.size())) return target;
    const BotPoint2 cur = poly[vertIdx];
    std::vector<BotPoint2> trial = poly;

    auto isValidPt = [&](const BotPoint2& p, std::string* err) -> bool {
        trial[vertIdx] = p;
        if (pairedBottomForStep2 != nullptr) {
            return validateOutlinePair(*pairedBottomForStep2, trial, err);
        }
        return validateOutline(trial, err);
    };
    auto roundPt = [&](float x, float y) -> BotPoint2 {
        if (snap) return {snapBp(x), snapBp(y)};
        return {std::clamp(std::round(x), kBpMin, kBpMax), std::clamp(std::round(y), kBpMin, kBpMax)};
    };

    const BotPoint2 rTarget = roundPt(target.x, target.y);
    if (isValidPt(rTarget, outReason)) return rTarget;

    outBlocked = true;
    BotPoint2 best = cur;
    float bestDist = std::hypot(rTarget.x - cur.x, rTarget.y - cur.y);
    auto consider = [&](const BotPoint2& c) {
        const float d = std::hypot(rTarget.x - c.x, rTarget.y - c.y);
        if (d + 1e-3f >= bestDist) return;
        if (isValidPt(c, nullptr)) {
            best = c;
            bestDist = d;
        }
    };

    // Axis-aligned slides preserve natural movement along walls/edges (e.g. wedgebot vertical slide).
    consider(roundPt(rTarget.x, cur.y));
    consider(roundPt(cur.x, rTarget.y));

    // Fine stepped interpolation from target back toward cur so drag stops cleanly right at the clearance boundary.
    constexpr int kSteps = 64;
    for (int s = 1; s < kSteps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(kSteps);
        const float ix = rTarget.x + (cur.x - rTarget.x) * t;
        const float iy = rTarget.y + (cur.y - rTarget.y) * t;
        consider(roundPt(ix, iy));
    }
    return best;
}

BotPoint2 clampDragBasePoint(const std::vector<BotPoint2>& bottomBp,
                             const std::vector<BotPoint2>& topBp,
                             int vertIdx,
                             const BotPoint2& target,
                             bool snap,
                             std::vector<BotPoint2>& outTopBp,
                             bool& outBlocked,
                             std::string* outReason) {
    outBlocked = false;
    outTopBp = topBp;
    if (vertIdx < 0 || vertIdx >= static_cast<int>(bottomBp.size())) return target;
    const bool hasPair = (topBp.size() == bottomBp.size());
    if (!hasPair) {
        return clampDragPoint(bottomBp, vertIdx, target, snap, nullptr, outBlocked, outReason);
    }

    const BotPoint2 cur = bottomBp[vertIdx];
    std::vector<BotPoint2> trialB = bottomBp;
    std::vector<BotPoint2> trialT = topBp;

    auto roundPt = [&](float x, float y) -> BotPoint2 {
        if (snap) return {snapBp(x), snapBp(y)};
        return {std::clamp(std::round(x), kBpMin, kBpMax), std::clamp(std::round(y), kBpMin, kBpMax)};
    };
    auto isValidBase = [&](const BotPoint2& p, std::vector<BotPoint2>& outT, std::string* err) -> bool {
        const float dx = p.x - cur.x;
        const float dy = p.y - cur.y;
        trialB[vertIdx] = p;
        trialT = topBp;
        trialT[vertIdx].x = std::clamp(topBp[vertIdx].x + dx, kBpMin, kBpMax);
        trialT[vertIdx].y = std::clamp(topBp[vertIdx].y + dy, kBpMin, kBpMax);
        if (validateOutlinePair(trialB, trialT, err)) {
            outT = trialT;
            return true;
        }
        return false;
    };

    const BotPoint2 rTarget = roundPt(target.x, target.y);
    if (isValidBase(rTarget, outTopBp, outReason)) return rTarget;

    outBlocked = true;
    BotPoint2 best = cur;
    std::vector<BotPoint2> bestT = topBp;
    float bestDist = std::hypot(rTarget.x - cur.x, rTarget.y - cur.y);
    auto consider = [&](const BotPoint2& c) {
        const float d = std::hypot(rTarget.x - c.x, rTarget.y - c.y);
        if (d + 1e-3f >= bestDist) return;
        std::vector<BotPoint2> candT;
        if (isValidBase(c, candT, nullptr)) {
            best = c;
            bestT = std::move(candT);
            bestDist = d;
        }
    };

    consider(roundPt(rTarget.x, cur.y));
    consider(roundPt(cur.x, rTarget.y));

    constexpr int kSteps = 64;
    for (int s = 1; s < kSteps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(kSteps);
        const float ix = rTarget.x + (cur.x - rTarget.x) * t;
        const float iy = rTarget.y + (cur.y - rTarget.y) * t;
        consider(roundPt(ix, iy));
    }
    outTopBp = std::move(bestT);
    return best;
}

bool trySetOutlinePoint(std::vector<BotPoint2>& bottomBp,
                        std::vector<BotPoint2>& topBp,
                        bool closed,
                        bool isStep2,
                        int vertIdx,
                        const BotPoint2& target,
                        std::string* outReason) {
    if (!std::isfinite(target.x) || !std::isfinite(target.y) ||
        target.x < kBpMin || target.x > kBpMax ||
        target.y < kBpMin || target.y > kBpMax) {
        if (outReason) *outReason = "Coordinates must be between 0 and 1000";
        return false;
    }
    const BotPoint2 p{std::round(target.x), std::round(target.y)};

    if (!closed && !isStep2) {
        if (vertIdx < 0 || vertIdx >= static_cast<int>(bottomBp.size())) {
            if (outReason) *outReason = "Invalid point index";
            return false;
        }
        std::vector<BotPoint2> trial = bottomBp;
        trial[vertIdx] = p;
        const size_t n = trial.size();
        for (size_t i = 0; i < n; ++i) {
            for (size_t j = i + 1; j < n; ++j) {
                if (std::hypot(trial[j].x - trial[i].x, trial[j].y - trial[i].y) < kClearanceTolBp) {
                    if (outReason) *outReason = kMsgTooClose;
                    return false;
                }
            }
        }
        for (size_t i = 0; i + 1 < n; ++i) {
            for (size_t k = 0; k < n; ++k) {
                if (k == i || k == i + 1) continue;
                if (distPointToSegment(trial[k], trial[i], trial[i + 1]) < kClearanceTolBp) {
                    if (outReason) *outReason = kMsgTooClose;
                    return false;
                }
            }
        }
        for (size_t i = 0; i + 1 < n; ++i) {
            for (size_t j = i + 2; j + 1 < n; ++j) {
                if (segmentsIntersectProper(trial[i], trial[i + 1], trial[j], trial[j + 1])) {
                    if (outReason) *outReason = kMsgCross;
                    return false;
                }
            }
        }
        bottomBp[vertIdx] = p;
        return true;
    }

    if (!closed) {
        if (outReason) *outReason = "Baseplate and topplate must match with >= 3 points";
        return false;
    }

    if (!isStep2) {
        if (vertIdx < 0 || vertIdx >= static_cast<int>(bottomBp.size())) {
            if (outReason) *outReason = "Invalid point index";
            return false;
        }
        std::vector<BotPoint2> trialB = bottomBp;
        trialB[vertIdx] = p;
        if (topBp.size() == bottomBp.size()) {
            const float dx = p.x - bottomBp[vertIdx].x;
            const float dy = p.y - bottomBp[vertIdx].y;
            std::vector<BotPoint2> trialT = topBp;
            trialT[vertIdx].x = std::clamp(std::round(topBp[vertIdx].x + dx), kBpMin, kBpMax);
            trialT[vertIdx].y = std::clamp(std::round(topBp[vertIdx].y + dy), kBpMin, kBpMax);
            std::string shiftErr;
            if (validateOutlinePair(trialB, trialT, &shiftErr)) {
                bottomBp = std::move(trialB);
                topBp = std::move(trialT);
                return true;
            }
            if (validateOutlinePair(trialB, topBp, nullptr)) {
                bottomBp = std::move(trialB);
                return true;
            }
            if (outReason) *outReason = shiftErr;
            return false;
        }
        if (!validateOutline(trialB, outReason)) return false;
        bottomBp = std::move(trialB);
        topBp = bottomBp;
        return true;
    }

    if (vertIdx < 0 || vertIdx >= static_cast<int>(topBp.size())) {
        if (outReason) *outReason = "Invalid point index";
        return false;
    }
    std::vector<BotPoint2> trialT = topBp;
    trialT[vertIdx] = p;
    if (!validateOutlinePair(bottomBp, trialT, outReason)) return false;
    topBp[vertIdx] = p;
    return true;
}

void normalizeWindingPair(std::vector<BotPoint2>& bottomBp, std::vector<BotPoint2>& topBp) {
    if (bottomBp.size() < 3) return;
    // Matches 141/141 stock .bot files (signedAreaBp > 0 in blueprint coords).
    if (signedAreaBp(bottomBp) < 0.0) {
        std::reverse(bottomBp.begin(), bottomBp.end());
        if (topBp.size() == bottomBp.size()) std::reverse(topBp.begin(), topBp.end());
    }
}

bool buildChassisGeometry(const std::vector<BotPoint2>& bottomIn,
                          const std::vector<BotPoint2>& topIn,
                          float heightM,
                          BuiltChassis& out,
                          std::string* outError) {
    out = {};
    if (bottomIn.size() < 3 || bottomIn.size() != topIn.size()) {
        if (outError) *outError = "Baseplate and topplate must match with >= 3 points";
        return false;
    }
    if (!validateOutlinePair(bottomIn, topIn, outError)) {
        return false;
    }

    out.bottomBp = bottomIn;
    out.topBp = topIn;
    for (auto& p : out.bottomBp) {
        p.x = std::clamp(std::round(p.x), kBpMin, kBpMax);
        p.y = std::clamp(std::round(p.y), kBpMin, kBpMax);
    }
    for (auto& p : out.topBp) {
        p.x = std::clamp(std::round(p.x), kBpMin, kBpMax);
        p.y = std::clamp(std::round(p.y), kBpMin, kBpMax);
    }
    out.heightM = std::max(0.05f, heightM);
    normalizeWindingPair(out.bottomBp, out.topBp);

    const size_t n = out.bottomBp.size();
    std::vector<Vec3> bWorld(n), tWorld(n);
    for (size_t i = 0; i < n; ++i) {
        bWorld[i] = bpToWorld(out.bottomBp[i], 0.f);
        tWorld[i] = bpToWorld(out.topBp[i], out.heightM);
    }

    std::vector<Island2D> islands;
    islands.reserve(2 + n);

    auto addVertex = [&](const Vec3& p, const Vec3& norm) -> int {
        const int vi = static_cast<int>(out.mesh.points.size());
        out.mesh.points.push_back(p);
        out.mesh.normals.push_back(norm);
        out.mesh.uvs.push_back(0.f);
        out.mesh.uvs.push_back(0.f);
        return vi;
    };

    auto addTriFace = [&](int groupId, int i0, int i1, int i2, const Vec3& expectedN) {
        ensureBotRawWinding(out.mesh, i0, i1, i2, expectedN);
        out.mesh.indices.push_back(i0);
        out.mesh.indices.push_back(i1);
        out.mesh.indices.push_back(i2);
        out.faceGroups.push_back({groupId, i0, i1, i2});
    };

    // Group 0: bottom cap (normal -Y)
    {
        Island2D isl;
        const Vec3 bn{0.f, -1.f, 0.f};
        float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;
        for (size_t i = 0; i < n; ++i) {
            minX = std::min(minX, bWorld[i].x); maxX = std::max(maxX, bWorld[i].x);
            minZ = std::min(minZ, bWorld[i].z); maxZ = std::max(maxZ, bWorld[i].z);
            isl.vertIndices.push_back(addVertex(bWorld[i], bn));
        }
        isl.w = std::max(1e-3f, maxX - minX);
        isl.h = std::max(1e-3f, maxZ - minZ);
        for (size_t i = 0; i < n; ++i) isl.localPts.push_back({bWorld[i].x - minX, bWorld[i].z - minZ});
        for (const auto& t : earClipCapXZ(bWorld)) {
            addTriFace(0, isl.vertIndices[t[0]], isl.vertIndices[t[1]], isl.vertIndices[t[2]], bn);
        }
        islands.push_back(std::move(isl));
    }

    // Group 1: top cap (normal +Y)
    std::vector<int> topCapVerts;
    {
        Island2D isl;
        const Vec3 tn{0.f, 1.f, 0.f};
        float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;
        for (size_t i = 0; i < n; ++i) {
            minX = std::min(minX, tWorld[i].x); maxX = std::max(maxX, tWorld[i].x);
            minZ = std::min(minZ, tWorld[i].z); maxZ = std::max(maxZ, tWorld[i].z);
            const int vi = addVertex(tWorld[i], tn);
            isl.vertIndices.push_back(vi);
            topCapVerts.push_back(vi);
        }
        isl.w = std::max(1e-3f, maxX - minX);
        isl.h = std::max(1e-3f, maxZ - minZ);
        for (size_t i = 0; i < n; ++i) isl.localPts.push_back({tWorld[i].x - minX, tWorld[i].z - minZ});
        for (const auto& t : earClipCapXZ(tWorld)) {
            addTriFace(1, isl.vertIndices[t[0]], isl.vertIndices[t[1]], isl.vertIndices[t[2]], tn);
        }
        islands.push_back(std::move(isl));
    }

    // Corner vertex groups (one per topplate corner, linking top cap + adjacent side top corners).
    out.cornerGroups.resize(n);
    for (size_t i = 0; i < n; ++i) out.cornerGroups[i].push_back(topCapVerts[i]);

    // Groups 2..N+1: flat-shaded side walls.
    // With signedAreaBp > 0 (CW in world XZ looking down from +Y), the outward right-hand normal in XZ is (-edge.z, 0, edge.x).
    for (size_t i = 0; i < n; ++i) {
        const size_t j = (i + 1) % n;
        const Vec3& b0 = bWorld[i];
        const Vec3& b1 = bWorld[j];
        const Vec3& t0 = tWorld[i];
        const Vec3& t1 = tWorld[j];
        const Vec3 edge = sub3(b1, b0);
        const Vec3 upEdge = sub3(t0, b0);
        // Symmetric Newell diagonal cross keeps slightly bent quads smoothly & evenly shaded.
        Vec3 sn = norm3(cross3(sub3(t1, b0), sub3(t0, b1)));
        const Vec3 radialHint{-edge.z, 0.f, edge.x};
        if (dot3(sn, radialHint) < 0.f) sn = {-sn.x, -sn.y, -sn.z};

        const int v0 = addVertex(b0, sn);
        const int v1 = addVertex(b1, sn);
        const int v2 = addVertex(t1, sn);
        const int v3 = addVertex(t0, sn);
        const int gId = static_cast<int>(2 + i);
        addTriFace(gId, v0, v1, v2, sn);
        addTriFace(gId, v0, v2, v3, sn);
        out.cornerGroups[i].push_back(v3);
        out.cornerGroups[j].push_back(v2);

        // True 3D planar orthonormal projection onto the side face's local (uAxis, vAxis) frame,
        // matching retail RA2 (wedgebot.bot / Bot0.bot): rectangular faces stay rectangular and
        // trapezoidal/tapered side walls map conformally with zero diagonal texture shear.
        const Vec3 uAxis = norm3(edge);
        const Vec3 rise0 = sub3(t0, b0);
        const Vec3 rise1 = sub3(t1, b1);
        const Vec3 avgUp{0.5f * (rise0.x + rise1.x), 0.5f * (rise0.y + rise1.y), 0.5f * (rise0.z + rise1.z)};
        const float du = dot3(avgUp, uAxis);
        Vec3 vRaw{avgUp.x - uAxis.x * du, avgUp.y - uAxis.y * du, avgUp.z - uAxis.z * du};
        if (dot3(vRaw, vRaw) < 1e-8f) {
            vRaw = cross3(sn, uAxis);
            if (vRaw.y < 0.f) vRaw = {-vRaw.x, -vRaw.y, -vRaw.z};
            if (dot3(vRaw, vRaw) < 1e-8f) vRaw = {0.f, 1.f, 0.f};
        }
        const Vec3 vAxis = norm3(vRaw);
        const Vec3 qPts[4] = {b0, b1, t1, t0};
        float uC[4], vC[4];
        float minU = 1e9f, maxU = -1e9f, minV = 1e9f, maxV = -1e9f;
        for (int k = 0; k < 4; ++k) {
            const Vec3 d = sub3(qPts[k], b0);
            uC[k] = dot3(d, uAxis);
            vC[k] = dot3(d, vAxis);
            minU = std::min(minU, uC[k]); maxU = std::max(maxU, uC[k]);
            minV = std::min(minV, vC[k]); maxV = std::max(maxV, vC[k]);
        }
        Island2D isl;
        isl.w = std::max(0.05f, maxU - minU);
        isl.h = std::max(0.05f, maxV - minV);
        isl.vertIndices = {v0, v1, v2, v3};
        isl.localPts = {
            {uC[0] - minU, vC[0] - minV},
            {uC[1] - minU, vC[1] - minV},
            {uC[2] - minU, vC[2] - minV},
            {uC[3] - minU, vC[3] - minV},
        };
        islands.push_back(std::move(isl));
        (void)upEdge;
    }

    // Uniform shelf packing into [8..248] x [8..248] pixel atlas (256x256 TGA).
    constexpr float kAtlasPx = 256.f;
    constexpr float kMarginPx = 8.f;
    constexpr float kPadPx = 10.f;
    constexpr float kUsablePx = kAtlasPx - 2.f * kMarginPx;

    auto tryPack = [&](float scale, bool commit) -> bool {
        float x = kMarginPx, y = kMarginPx, rowH = 0.f;
        for (Island2D& isl : islands) {
            const float pw = std::max(4.f, isl.w * scale);
            const float ph = std::max(4.f, isl.h * scale);
            if (pw > kUsablePx || ph > kUsablePx) return false;
            if (x + pw > kMarginPx + kUsablePx) {
                x = kMarginPx;
                y += rowH + kPadPx;
                rowH = 0.f;
            }
            if (y + ph > kMarginPx + kUsablePx) return false;
            if (commit) {
                isl.placeX = x;
                isl.placeY = y;
            }
            x += pw + kPadPx;
            rowH = std::max(rowH, ph);
        }
        return true;
    };

    float lo = 1.f, hi = 240.f;
    for (int it = 0; it < 20; ++it) {
        const float mid = 0.5f * (lo + hi);
        if (tryPack(mid, false)) lo = mid;
        else hi = mid;
    }
    const float bestScale = lo;
    tryPack(bestScale, true);

    out.uvPolys.reserve(islands.size());
    out.uvRects.reserve(islands.size());
    for (size_t gi = 0; gi < islands.size(); ++gi) {
        const Island2D& isl = islands[gi];
        std::vector<BotPoint2> poly;
        poly.reserve(isl.localPts.size());
        float rx0 = kAtlasPx, ry0 = kAtlasPx, rx1 = 0.f, ry1 = 0.f;
        for (size_t k = 0; k < isl.localPts.size(); ++k) {
            const float px = std::clamp(isl.placeX + isl.localPts[k].x * bestScale, kMarginPx, kAtlasPx - kMarginPx);
            const float py = std::clamp(kAtlasPx - (isl.placeY + isl.localPts[k].y * bestScale), kMarginPx, kAtlasPx - kMarginPx);
            const int vi = isl.vertIndices[k];
            out.mesh.uvs[static_cast<size_t>(vi) * 2] = px / kAtlasPx;
            out.mesh.uvs[static_cast<size_t>(vi) * 2 + 1] = py / kAtlasPx;
            poly.push_back({px, py});
            rx0 = std::min(rx0, px); rx1 = std::max(rx1, px);
            ry0 = std::min(ry0, py); ry1 = std::max(ry1, py);
        }
        out.uvPolys.push_back(std::move(poly));
        out.uvRects.push_back({
            static_cast<int>(gi),
            std::max(0, static_cast<int>(std::floor(rx0)) - 2),
            std::max(0, static_cast<int>(std::floor(ry0)) - 2),
            std::min(255, static_cast<int>(std::ceil(rx1)) + 2),
            std::min(255, static_cast<int>(std::ceil(ry1)) + 2),
        });
    }

    // Exact 3D mesh surface area (matches FUN_0044d710).
    double area = 0.0;
    for (size_t i = 0; i + 2 < out.mesh.indices.size(); i += 3) {
        const Vec3& p0 = out.mesh.points[out.mesh.indices[i]];
        const Vec3& p1 = out.mesh.points[out.mesh.indices[i + 1]];
        const Vec3& p2 = out.mesh.points[out.mesh.indices[i + 2]];
        const Vec3 cr = cross3(sub3(p1, p0), sub3(p2, p0));
        area += 0.5 * std::sqrt(static_cast<double>(cr.x) * cr.x +
                                static_cast<double>(cr.y) * cr.y +
                                static_cast<double>(cr.z) * cr.z);
    }
    out.surfaceArea = static_cast<float>(area);
    return true;
}

std::vector<uint8_t> makeDefaultWhiteChassisSkinTga() {
    constexpr int kW = 256, kH = 256;
    std::vector<uint8_t> rgba(static_cast<size_t>(kW) * kH * 4, 255);
    // Match retail unpainted white chassis skin (BGR=255, A=0 as seen in tinybot/giantbot).
    for (size_t i = 3; i < rgba.size(); i += 4) rgba[i] = 0;
    return encodeTga32TopDown(kW, kH, rgba.data());
}

std::vector<uint8_t> loadBmpToChassisSkinTga(const std::string& bmpPath) {
    std::ifstream f(bmpPath, std::ios::binary | std::ios::ate);
    if (!f) return {};
    const std::streamsize sz = f.tellg();
    if (sz < 54) return {};
    std::vector<uint8_t> data(static_cast<size_t>(sz));
    f.seekg(0, std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(data.data()), sz)) return {};
    if (data[0] != 'B' || data[1] != 'M') return {};

    auto u16 = [&](size_t off) -> uint16_t {
        return static_cast<uint16_t>(data[off]) | (static_cast<uint16_t>(data[off + 1]) << 8);
    };
    auto u32 = [&](size_t off) -> uint32_t {
        return static_cast<uint32_t>(data[off]) |
               (static_cast<uint32_t>(data[off + 1]) << 8) |
               (static_cast<uint32_t>(data[off + 2]) << 16) |
               (static_cast<uint32_t>(data[off + 3]) << 24);
    };
    auto i32 = [&](size_t off) -> int32_t {
        return static_cast<int32_t>(u32(off));
    };

    const uint32_t pxOff = u32(10);
    const uint32_t dibSize = u32(14);
    if (dibSize < 40 || pxOff >= data.size()) return {};
    const int32_t w = i32(18);
    const int32_t hRaw = i32(22);
    const uint16_t planes = u16(26);
    const uint16_t bpp = u16(28);
    const uint32_t compression = u32(30);
    if (w <= 0 || hRaw == 0 || planes != 1 || compression != 0 || (bpp != 24 && bpp != 32)) return {};

    const bool topDown = (hRaw < 0);
    const int32_t h = topDown ? -hRaw : hRaw;
    const size_t bytesPerPx = bpp / 8;
    const size_t rowStride = ((static_cast<size_t>(w) * bytesPerPx + 3) / 4) * 4;
    if (static_cast<size_t>(pxOff) + rowStride * static_cast<size_t>(h) > data.size()) return {};

    constexpr int kOutW = 256, kOutH = 256;
    std::vector<uint8_t> rgba(static_cast<size_t>(kOutW) * kOutH * 4, 255);
    for (int y = 0; y < kOutH; ++y) {
        const int srcY = (h == kOutH) ? y : (y * h) / kOutH;
        const int fileRow = topDown ? srcY : (h - 1 - srcY);
        const uint8_t* rowPtr = data.data() + pxOff + static_cast<size_t>(fileRow) * rowStride;
        uint8_t* dstRow = rgba.data() + static_cast<size_t>(y) * kOutW * 4;
        for (int x = 0; x < kOutW; ++x) {
            const int srcX = (w == kOutW) ? x : (x * w) / kOutW;
            const uint8_t* s = rowPtr + static_cast<size_t>(srcX) * bytesPerPx;
            uint8_t* d = dstRow + static_cast<size_t>(x) * 4;
            d[0] = s[2];  // R
            d[1] = s[1];  // G
            d[2] = s[0];  // B
            d[3] = 255;   // A
        }
    }
    return encodeTga32TopDown(kOutW, kOutH, rgba.data());
}

std::vector<ArmorDefinition> defaultArmorDefinitions() {
    return {
        {"Plastic", "Plastic armor is very lightweight, but offers little protection from attack.",
         "botlab/armor_plastic.tga", 0, 8.f, 0.f, 0.f, 80.f},
        {"Aluminum", "Aluminum armor is a standard-weight metal that provides some protection.",
         "botlab/armor_aluminum.tga", 1, 12.f, 0.f, 0.f, 100.f},
        {"Titanium", "Titanium armor is heavier than aluminum, but offers greater strength.",
         "botlab/armor_titanium.tga", 3, 16.f, 0.f, 0.f, 150.f},
        {"Steel", "Steel armor is quite heavy, but is a very strong defense.",
         "botlab/armor_steel.tga", 2, 20.f, 0.f, 0.f, 175.f},
    };
}

std::vector<ArmorDefinition> parseArmorDefinitions(std::string_view text) {
    if (text.size() >= 3 &&
        static_cast<uint8_t>(text[0]) == 0xEF &&
        static_cast<uint8_t>(text[1]) == 0xBB &&
        static_cast<uint8_t>(text[2]) == 0xBF) {
        text.remove_prefix(3);
    }

    auto trimLine = [](std::string_view s) -> std::string {
        size_t a = 0;
        while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) ++a;
        size_t b = s.size();
        while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r')) --b;
        return std::string(s.substr(a, b - a));
    };

    std::vector<std::string> lines;
    size_t pos = 0;
    while (pos <= text.size()) {
        const size_t nl = text.find('\n', pos);
        const std::string_view raw = (nl == std::string_view::npos)
                                         ? text.substr(pos)
                                         : text.substr(pos, nl - pos);
        std::string trimmed = trimLine(raw);
        if (!trimmed.empty()) lines.push_back(std::move(trimmed));
        if (nl == std::string_view::npos) break;
        pos = nl + 1;
    }

    std::vector<ArmorDefinition> out;
    for (size_t i = 0; i + 3 < lines.size(); i += 4) {
        ArmorDefinition def;
        def.name = lines[i];
        def.description = lines[i + 1];
        def.iconRel = lines[i + 2];
        std::replace(def.iconRel.begin(), def.iconRel.end(), '\\', '/');

        std::istringstream iss(lines[i + 3]);
        std::vector<float> vals;
        float v = 0.f;
        while (iss >> v) vals.push_back(v);
        if (vals.size() < 4) continue;

        if (vals.size() >= 5) {
            def.id = static_cast<int>(std::lround(vals[0]));
            def.weight = vals[1];
            def.extra0 = vals[2];
            def.extra1 = vals[3];
            def.strength = vals[4];
        } else {
            def.id = static_cast<int>(std::lround(vals[0]));
            def.weight = vals[1];
            def.extra0 = vals[2];
            def.extra1 = 0.f;
            def.strength = vals[3];
        }

        if (def.name.empty() || def.weight <= 0.f || def.strength <= 0.f) continue;
        out.push_back(std::move(def));
    }
    return out;
}

std::vector<ArmorDefinition> loadArmorDefinitions(const std::string& assetsRoot) {
    namespace fs = std::filesystem;
    if (!assetsRoot.empty()) {
        std::error_code ec;
        const fs::path root(assetsRoot);
        const fs::path loosePath = root / "Armor_Definitions.txt";
        if (fs::is_regular_file(loosePath, ec) && !ec) {
            std::ifstream f(loosePath, std::ios::binary);
            if (f) {
                std::string content((std::istreambuf_iterator<char>(f)),
                                    std::istreambuf_iterator<char>());
                auto parsed = parseArmorDefinitions(content);
                if (!parsed.empty()) return parsed;
            }
        }

        const fs::path cfzPath = root / "RA2.cfz";
        ec.clear();
        if (fs::is_regular_file(cfzPath, ec) && !ec) {
            const auto sz = fs::file_size(cfzPath, ec);
            if (!ec && sz >= 16) {
                char magic[4] = {};
                std::ifstream f(cfzPath, std::ios::binary);
                if (f.read(magic, 4) && std::memcmp(magic, "CFL3", 4) == 0) {
                    f.close();
                    try {
                        const std::vector<CfzEntry> entries = loadCfzFile(cfzPath.string());
                        auto toLowerStr = [](std::string s) {
                            std::transform(s.begin(), s.end(), s.begin(),
                                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                            return s;
                        };
                        for (const CfzEntry& e : entries) {
                            std::string norm = e.name;
                            std::replace(norm.begin(), norm.end(), '\\', '/');
                            const size_t slash = norm.rfind('/');
                            const std::string base = (slash == std::string::npos) ? norm : norm.substr(slash + 1);
                            if (toLowerStr(base) == "armor_definitions.txt") {
                                std::string_view sv(reinterpret_cast<const char*>(e.data.data()), e.data.size());
                                auto parsed = parseArmorDefinitions(sv);
                                if (!parsed.empty()) return parsed;
                            }
                        }
                    } catch (...) {
                        // Fall through to built-in Stock v1.4 defaults.
                    }
                }
            }
        }
    }
    return defaultArmorDefinitions();
}

}  // namespace ra2::chassis
