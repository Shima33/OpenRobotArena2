#include "game/component_placer.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <queue>
#include <unordered_set>

#include "game/chassis_builder.hpp"

namespace ra2::placer {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.f;

Vec3 add3(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 sub3(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 mul3(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 norm3(Vec3 v) {
    const float l = std::sqrt(dot3(v, v));
    return l > 1e-8f ? mul3(v, 1.f / l) : Vec3{0.f, 0.f, 1.f};
}

Vec3 transformPt(const Mat4& m, Vec3 p) {
    return {
        p.x * m.m[0][0] + p.y * m.m[1][0] + p.z * m.m[2][0] + m.m[3][0],
        p.x * m.m[0][1] + p.y * m.m[1][1] + p.z * m.m[2][1] + m.m[3][1],
        p.x * m.m[0][2] + p.y * m.m[1][2] + p.z * m.m[2][2] + m.m[3][2],
    };
}

Vec3 transformDir(const Mat4& m, Vec3 d) {
    return {
        d.x * m.m[0][0] + d.y * m.m[1][0] + d.z * m.m[2][0],
        d.x * m.m[0][1] + d.y * m.m[1][1] + d.z * m.m[2][1],
        d.x * m.m[0][2] + d.y * m.m[1][2] + d.z * m.m[2][2],
    };
}

std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trimCopy(std::string_view v) {
    size_t a = 0;
    while (a < v.size() && std::isspace(static_cast<unsigned char>(v[a]))) ++a;
    size_t b = v.size();
    while (b > a && std::isspace(static_cast<unsigned char>(v[b - 1]))) --b;
    return std::string(v.substr(a, b - a));
}

bool ieqStr(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i])))
            return false;
    }
    return true;
}

float wrapAngleDeg360(float deg) {
    float w = std::fmod(deg, 360.f);
    if (w < 0.f) w += 360.f;
    if (w >= 359.999f) w = 0.f;
    return w;
}

bool pointInPolygonXZ(float px, float pz, const std::vector<Vec3>& poly) {
    if (poly.size() < 3) return false;
    bool inside = false;
    const size_t n = poly.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const float xi = poly[i].x, zi = poly[i].z;
        const float xj = poly[j].x, zj = poly[j].z;
        const bool intersect = ((zi > pz) != (zj > pz)) &&
                               (px < (xj - xi) * (pz - zi) / ((zj - zi) + 1e-12f) + xi);
        if (intersect) inside = !inside;
    }
    return inside;
}

bool obbsOverlap(const Obb& a, const Obb& b, float shrinkMargin) {
    const Vec3 ae{
        std::max(0.001f, a.halfExtents.x - shrinkMargin),
        std::max(0.001f, a.halfExtents.y - shrinkMargin),
        std::max(0.001f, a.halfExtents.z - shrinkMargin),
    };
    const Vec3 be{
        std::max(0.001f, b.halfExtents.x - shrinkMargin),
        std::max(0.001f, b.halfExtents.y - shrinkMargin),
        std::max(0.001f, b.halfExtents.z - shrinkMargin),
    };
    const float aE[3] = {ae.x, ae.y, ae.z};
    const float bE[3] = {be.x, be.y, be.z};
    const Vec3 t = sub3(b.center, a.center);

    float R[3][3], AbsR[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            R[i][j] = dot3(a.axes[i], b.axes[j]);
            AbsR[i][j] = std::fabs(R[i][j]) + 1e-5f;
        }
    }
    const float tA[3] = {dot3(t, a.axes[0]), dot3(t, a.axes[1]), dot3(t, a.axes[2])};

    // Axes A0, A1, A2
    for (int i = 0; i < 3; ++i) {
        const float ra = aE[i];
        const float rb = bE[0] * AbsR[i][0] + bE[1] * AbsR[i][1] + bE[2] * AbsR[i][2];
        if (std::fabs(tA[i]) > ra + rb) return false;
    }
    // Axes B0, B1, B2
    for (int j = 0; j < 3; ++j) {
        const float ra = aE[0] * AbsR[0][j] + aE[1] * AbsR[1][j] + aE[2] * AbsR[2][j];
        const float rb = bE[j];
        const float proj = std::fabs(tA[0] * R[0][j] + tA[1] * R[1][j] + tA[2] * R[2][j]);
        if (proj > ra + rb) return false;
    }
    // Cross axes Ai x Bj
    for (int i = 0; i < 3; ++i) {
        const int i1 = (i + 1) % 3;
        const int i2 = (i + 2) % 3;
        for (int j = 0; j < 3; ++j) {
            const int j1 = (j + 1) % 3;
            const int j2 = (j + 2) % 3;
            const float ra = aE[i1] * AbsR[i2][j] + aE[i2] * AbsR[i1][j];
            const float rb = bE[j1] * AbsR[i][j2] + bE[j2] * AbsR[i][j1];
            const float proj = std::fabs(tA[i2] * R[i1][j] - tA[i1] * R[i2][j]);
            if (proj > ra + rb) return false;
        }
    }
    return true;
}

bool obbIntersectsTriangle(const Obb& obb, Vec3 v0, Vec3 v1, Vec3 v2, float shrinkMargin) {
    // Transform triangle vertices into OBB local space (center at origin, unit axes).
    const Vec3 he{
        std::max(0.001f, obb.halfExtents.x - shrinkMargin),
        std::max(0.001f, obb.halfExtents.y - shrinkMargin),
        std::max(0.001f, obb.halfExtents.z - shrinkMargin),
    };
    auto toLocal = [&](Vec3 p) -> Vec3 {
        const Vec3 d = sub3(p, obb.center);
        return {dot3(d, obb.axes[0]), dot3(d, obb.axes[1]), dot3(d, obb.axes[2])};
    };
    const Vec3 a = toLocal(v0), b = toLocal(v1), c = toLocal(v2);
    const Vec3 e[3] = {sub3(b, a), sub3(c, b), sub3(a, c)};

    // Test 3 box face normals.
    auto checkBoxAxis = [&](float p0, float p1, float p2, float h) -> bool {
        const float mn = std::min({p0, p1, p2});
        const float mx = std::max({p0, p1, p2});
        return mn <= h && mx >= -h;
    };
    if (!checkBoxAxis(a.x, b.x, c.x, he.x)) return false;
    if (!checkBoxAxis(a.y, b.y, c.y, he.y)) return false;
    if (!checkBoxAxis(a.z, b.z, c.z, he.z)) return false;

    // Test triangle normal.
    const Vec3 tn = cross3(e[0], e[1]);
    const float rTn = he.x * std::fabs(tn.x) + he.y * std::fabs(tn.y) + he.z * std::fabs(tn.z);
    if (std::fabs(dot3(tn, a)) > rTn) return false;

    // Test 9 cross-product axes (box axes x triangle edges).
    const Vec3 boxAxes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const Vec3 ax = cross3(boxAxes[j], e[i]);
            const float l2 = dot3(ax, ax);
            if (l2 < 1e-10f) continue;
            const float p0 = dot3(a, ax), p1 = dot3(b, ax), p2 = dot3(c, ax);
            const float r = he.x * std::fabs(ax.x) + he.y * std::fabs(ax.y) + he.z * std::fabs(ax.z);
            if (std::min({p0, p1, p2}) > r || std::max({p0, p1, p2}) < -r) return false;
        }
    }
    return true;
}

const PlacedPart* findPlacedPart(const AssembledBot& assembled, int compIdx) {
    for (const PlacedPart& p : assembled.parts) {
        if (p.componentIndex == compIdx) return &p;
    }
    return nullptr;
}

bool isSmartZoneComponent(const BotComponent& c, const ComponentCatalog& catalog) {
    if (c.type == "SmartZone") return true;
    const ComponentStats* st = catalog.statsFor(c.file);
    return st && st->base == "SmartZone";
}

}  // namespace

float clampBurstStartDeg(float deg, float stepDeg) {
    return std::clamp(ra2::chassis::snapAngleDeg(deg, stepDeg), kMinBurstStartDeg, kMaxBurstStartDeg);
}

float clampBurstEndDeg(float deg, float stepDeg) {
    return std::clamp(ra2::chassis::snapAngleDeg(deg, stepDeg), -kMaxBurstArcDeg, kMaxBurstArcDeg);
}

std::uint32_t parseAttachFlags(const std::string& attachKind) {
    std::uint32_t flags = kAttachNone;
    size_t start = 0;
    while (start <= attachKind.size()) {
        size_t comma = attachKind.find(',', start);
        if (comma == std::string::npos) comma = attachKind.size();
        const std::string tok = toLower(trimCopy(std::string_view(attachKind).substr(start, comma - start)));
        // Use prefix checks so stock GMF typos like "Generic_MMass = 0.000000" still parse cleanly.
        if (tok.rfind("base_f", 0) == 0) flags |= kAttachBaseF;
        else if (tok.rfind("generic_m", 0) == 0) flags |= kAttachGenericM;
        else if (tok.rfind("generic_f", 0) == 0) flags |= kAttachGenericF;
        else if (tok.rfind("axle_m", 0) == 0) flags |= kAttachAxleM;
        else if (tok.rfind("axle_f", 0) == 0) flags |= kAttachAxleF;
        if (comma == attachKind.size()) break;
        start = comma + 1;
    }
    return flags;
}

bool canAttachToChassis(std::uint32_t childFlags, bool componentFreedom) {
    if (componentFreedom) return childFlags != kAttachNone;
    return (childFlags & kAttachBaseF) != 0;
}

bool attachPointsCompatible(std::uint32_t parentFlags, std::uint32_t childFlags, bool componentFreedom) {
    if (componentFreedom) return parentFlags != kAttachNone && childFlags != kAttachNone;
    // Retail RA2 FUN_0045c4c0: strictly directional Male (_M) on parent -> Female (_F) on child.
    if ((parentFlags & kAttachGenericM) && (childFlags & kAttachGenericF)) return true;
    if ((parentFlags & kAttachAxleM) && (childFlags & kAttachAxleF)) return true;
    return false;
}

bool isSelectableChildMount(std::uint32_t flags, bool componentFreedom) {
    if (componentFreedom) return true;
    // Retail RA2 FUN_0042e650: exclude pure male points (Generic_M / Axle_M) from child mount selection.
    return (flags & (kAttachBaseF | kAttachGenericF | kAttachAxleF)) != 0;
}

std::vector<AttachPointInfo> listAttachPoints(const GmfModel& model) {
    std::vector<AttachPointInfo> out;
    for (const GmfObject& o : model.objects) {
        if (o.type != 21 || o.attachId < 0) continue;
        AttachPointInfo ap;
        ap.id = o.attachId;
        ap.flags = parseAttachFlags(o.attachKind);
        ap.localPos = {o.tm.m[3][0], o.tm.m[3][1], o.tm.m[3][2]};
        ap.localNormal = norm3({o.tm.m[2][0], o.tm.m[2][1], o.tm.m[2][2]});
        ap.tm = o.tm;
        ap.host = o.attachHost;
        out.push_back(std::move(ap));
    }
    std::sort(out.begin(), out.end(), [](const AttachPointInfo& a, const AttachPointInfo& b) {
        return a.id < b.id;
    });
    return out;
}

std::vector<AttachPointInfo> listSelectableAttachPoints(const GmfModel& model, bool componentFreedom) {
    const auto all = listAttachPoints(model);
    if (componentFreedom) return all;
    std::vector<AttachPointInfo> out;
    for (const auto& ap : all) {
        if (isSelectableChildMount(ap.flags, false)) out.push_back(ap);
    }
    return out.empty() ? all : out;
}

int defaultMountId(const GmfModel& model, bool componentFreedom) {
    const auto aps = listAttachPoints(model);
    for (const auto& ap : aps) {
        if (canAttachToChassis(ap.flags, false)) return ap.id;
    }
    for (const auto& ap : aps) {
        if (isSelectableChildMount(ap.flags, componentFreedom)) return ap.id;
    }
    return aps.empty() ? 1 : aps.front().id;
}

BotComponent makeChassisPlacement(const std::string& type,
                                  const std::string& canonicalFile,
                                  int mountId,
                                  Vec3 posXZ,
                                  float heightM,
                                  float angleDeg,
                                  float angleStepDeg) {
    BotComponent c;
    c.parent = 0;
    c.parentMount = 0;
    c.mount = mountId;
    c.pos = {posXZ.x, 0.f, posXZ.z};
    for (int i = 0; i < 4; ++i) c.quat[i] = kBaseplateQuat[i];
    c.height = heightM;
    c.angle = wrapAngleDeg360(ra2::chassis::snapAngleDeg(angleDeg, angleStepDeg)) * kDegToRad;
    c.type = type;
    c.file = canonicalFile;
    if (type == "BurstMotor") {
        c.hasBurstLimits = true;
        c.burstStart = 0.f;
        c.burstEnd = kPi * 0.5f;
    } else if (type == "SmartZone") {
        c.smartZoneName = "unnamed zone";
    }
    return c;
}

BotComponent makeAttachedPlacement(const std::string& type,
                                   const std::string& canonicalFile,
                                   int parentCompIdx,
                                   int parentMountId,
                                   int mountId,
                                   float angleDeg,
                                   float angleStepDeg) {
    BotComponent c;
    c.parent = parentCompIdx;
    c.parentMount = parentMountId;
    c.mount = mountId;
    c.pos = {0.f, 0.f, 0.f};
    c.quat[0] = c.quat[1] = c.quat[2] = 0.f;
    c.quat[3] = 1.f;
    c.height = 0.f;
    c.angle = wrapAngleDeg360(ra2::chassis::snapAngleDeg(angleDeg, angleStepDeg)) * kDegToRad;
    c.type = type;
    c.file = canonicalFile;
    if (type == "BurstMotor") {
        c.hasBurstLimits = true;
        c.burstStart = 0.f;
        c.burstEnd = kPi * 0.5f;
    } else if (type == "SmartZone") {
        c.smartZoneName = "unnamed zone";
    }
    return c;
}

Mat4 computeCandidateWorld(const Bot& bot,
                           const AssembledBot& assembled,
                           const BotComponent& candidate,
                           const GmfModel& candModel,
                           const ComponentCatalog& catalog) {
    const GmfObject* own = candModel.attachPoint(candidate.mount);
    const Mat4 ownFrame = computeOwnMountFrame(candModel, catalog.masterFor(candidate.file), own);

    const PlacedPart* parentPart = (candidate.parent > 0 && candidate.parent < static_cast<int>(bot.components.size()))
        ? findPlacedPart(assembled, candidate.parent)
        : nullptr;
    const bool onChassis = !parentPart || !parentPart->model;
    Mat4 target;
    if (onChassis) {
        target = fromQuat(candidate.quat[0], candidate.quat[1], candidate.quat[2], candidate.quat[3]) *
                 translation({candidate.pos.x, candidate.pos.y + candidate.height, candidate.pos.z});
    } else {
        const GmfObject* pp = parentPart->model->attachPoint(candidate.parentMount);
        target = computeChildTargetTm(
            *parentPart->model,
            catalog.masterFor(bot.components[candidate.parent].file),
            pp,
            parentPart->hingeHost,
            parentPart->hingeDelta,
            parentPart->world,
            candidate.pos,
            candidate.quat);
    }
    float ang = -candidate.angle;
    if (onChassis) ang += kPi;
    return inverseAffine(ownFrame) * rotationZ(ang) * target;
}

bool isAttachPointOccupied(const Bot& bot, int compIdx, int attachId) {
    if (compIdx < 0 || compIdx >= static_cast<int>(bot.components.size())) return true;
    if (bot.components[compIdx].mount == attachId) return true;
    for (size_t j = 0; j < bot.components.size(); ++j) {
        if (static_cast<int>(j) == compIdx) continue;
        if (bot.components[j].parent == compIdx && bot.components[j].parentMount == attachId) return true;
    }
    return false;
}

std::vector<HostAttachSlot> findCompatibleHostSlots(const Bot& bot,
                                                    const AssembledBot& assembled,
                                                    std::uint32_t childMountFlags,
                                                    bool componentFreedom) {
    std::vector<HostAttachSlot> out;
    if (childMountFlags == kAttachNone) return out;
    for (const PlacedPart& p : assembled.parts) {
        if (p.componentIndex < 1 || !p.model) continue;
        if (p.componentIndex >= static_cast<int>(bot.components.size())) continue;
        if (!componentFreedom && componentChainDepth(bot, p.componentIndex) >= kMaxChainDepth) continue;
        for (const GmfObject& o : p.model->objects) {
            if (o.type != 21 || o.attachId < 0) continue;
            if (isAttachPointOccupied(bot, p.componentIndex, o.attachId)) continue;
            const std::uint32_t pFlags = parseAttachFlags(o.attachKind);
            if (!attachPointsCompatible(pFlags, childMountFlags, componentFreedom)) continue;
            const Mat4 ow = computeParentAttachTm(*p.model, "", &o, p.hingeHost, p.hingeDelta) * p.world;
            HostAttachSlot slot;
            slot.parentComp = p.componentIndex;
            slot.parentMount = o.attachId;
            slot.worldPos = {ow.m[3][0], ow.m[3][1], ow.m[3][2]};
            slot.worldNormal = norm3({ow.m[2][0], ow.m[2][1], ow.m[2][2]});
            slot.flags = pFlags;
            out.push_back(slot);
        }
    }
    return out;
}

std::vector<CandidateAttachPoint> computeCandidateAttachPoints(
    const GmfModel& candModel,
    const std::string& masterName,
    const Mat4& candWorld,
    int selectedMountId,
    const std::string& hingeHost,
    const Mat4& hingeDelta,
    bool componentFreedom) {
    std::vector<CandidateAttachPoint> out;
    for (const GmfObject& o : candModel.objects) {
        if (o.type != 21 || o.attachId < 0) continue;
        const Mat4 apWorld = computeParentAttachTm(candModel, masterName, &o, hingeHost, hingeDelta) * candWorld;
        CandidateAttachPoint cap;
        cap.id = o.attachId;
        cap.flags = parseAttachFlags(o.attachKind);
        cap.worldPos = {apWorld.m[3][0], apWorld.m[3][1], apWorld.m[3][2]};
        cap.worldNormal = norm3({apWorld.m[2][0], apWorld.m[2][1], apWorld.m[2][2]});
        cap.isSelectedMount = (o.attachId == selectedMountId);
        cap.canHostChild = componentFreedom
            ? (cap.flags != kAttachNone)
            : ((cap.flags & (kAttachGenericM | kAttachAxleM)) != 0);
        out.push_back(cap);
    }
    std::sort(out.begin(), out.end(), [](const CandidateAttachPoint& a, const CandidateAttachPoint& b) {
        return a.id < b.id;
    });
    return out;
}

std::vector<Obb> extractComponentObbs(const GmfModel& model,
                                      const Mat4& world,
                                      const PlacedPart* placedPart,
                                      const ComponentStats* stats) {
    auto isHelperMesh = [](const std::string& low) -> bool {
        return low.find("traction") != std::string::npos ||
               low.find("zone") != std::string::npos ||
               low.find("_sim") != std::string::npos;
    };
    auto isCollisionProxyObj = [&](const GmfObject& o, const std::string& low) -> bool {
        if (o.type == 24) return true;
        if (low.find("collision") != std::string::npos) return true;
        if (low.rfind("h_", 0) == 0) return true;
        for (const std::string& p : model.collisionProxies) {
            if (ieqStr(p, o.name)) return true;
        }
        if (model.isHiddenBodyCollisionMesh(o)) return true;
        return false;
    };

    std::vector<const GmfObject*> chosen;
    for (const GmfObject& o : model.objects) {
        if ((o.type != 2 && o.type != 24) || o.mesh.verts.empty()) continue;
        const std::string low = toLower(o.name);
        if (isHelperMesh(low)) continue;
        if (isCollisionProxyObj(o, low)) chosen.push_back(&o);
    }
    if (chosen.empty()) {
        for (const GmfObject& o : model.objects) {
            if (o.type != 2 || o.mesh.verts.empty()) continue;
            const std::string low = toLower(o.name);
            if (isHelperMesh(low)) continue;
            chosen.push_back(&o);
        }
    }

    auto isMotorLikeBase = [](const std::string& base) -> bool {
        return ieqStr(base, "SpinMotor") || ieqStr(base, "BurstMotor") ||
               ieqStr(base, "ServoMotor") || ieqStr(base, "Steering") ||
               ieqStr(base, "AxleMount") || ieqStr(base, "BurstPiston") ||
               ieqStr(base, "ServoPiston");
    };
    const bool motorLike = stats && isMotorLikeBase(stats->base);

    auto isInPassthruList = [&](const std::string& low) -> bool {
        if (!stats) return false;
        for (const std::string& pt : stats->passthruMeshes) {
            if (low == pt) return true;
        }
        return false;
    };

    auto isMotorAxleName = [&](const std::string& objName, const std::string& low) -> bool {
        for (const GmfHinge& hg : model.hinges) {
            if (!hg.b2.empty() && ieqStr(hg.b2, objName)) return true;
            for (const GmfBodyTm& bt : model.allBodies) {
                if (!hg.b2.empty() && ieqStr(bt.name, hg.b2) &&
                    !bt.geoproxy.empty() && ieqStr(bt.geoproxy, objName)) {
                    return true;
                }
            }
        }
        if (stats && !stats->attachingMesh.empty() && ieqStr(objName, stats->attachingMesh)) {
            return true;
        }
        if (motorLike && (low.find("axle") != std::string::npos ||
                          low.find("shaft") != std::string::npos ||
                          isInPassthruList(low))) {
            return true;
        }
        return false;
    };

    auto isPassthruName = [&](const std::string& objName, const std::string& low, bool motorAxle) -> bool {
        if (motorAxle) return true;
        if (isInPassthruList(low)) return true;
        for (const GmfBodyTm& bt : model.allBodies) {
            if (bt.noCollision && (ieqStr(bt.geoproxy, objName) || ieqStr(bt.name, objName))) {
                return true;
            }
        }
        return false;
    };

    std::vector<Obb> out;
    out.reserve(chosen.size());
    for (const GmfObject* o : chosen) {
        Vec3 mn{1e9f, 1e9f, 1e9f}, mx{-1e9f, -1e9f, -1e9f};
        for (const Vec3& v : o->mesh.verts) {
            mn.x = std::min(mn.x, v.x); mn.y = std::min(mn.y, v.y); mn.z = std::min(mn.z, v.z);
            mx.x = std::max(mx.x, v.x); mx.y = std::max(mx.y, v.y); mx.z = std::max(mx.z, v.z);
        }
        const Vec3 localC{(mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f, (mn.z + mx.z) * 0.5f};
        const Vec3 localH{(mx.x - mn.x) * 0.5f, (mx.y - mn.y) * 0.5f, (mx.z - mn.z) * 0.5f};
        if (localH.x < 1e-4f && localH.y < 1e-4f && localH.z < 1e-4f) continue;

        const Mat4 ow = placedPart ? placedPart->objectWorld(*o) : (model.resolveObjectTm(*o) * world);
        const std::string low = toLower(o->name);
        Obb obb;
        obb.center = transformPt(ow, localC);
        const Vec3 rawX = transformDir(ow, {1.f, 0.f, 0.f});
        const Vec3 rawY = transformDir(ow, {0.f, 1.f, 0.f});
        const Vec3 rawZ = transformDir(ow, {0.f, 0.f, 1.f});
        const float sx = std::sqrt(dot3(rawX, rawX));
        const float sy = std::sqrt(dot3(rawY, rawY));
        const float sz = std::sqrt(dot3(rawZ, rawZ));
        obb.axes[0] = sx > 1e-8f ? mul3(rawX, 1.f / sx) : Vec3{1, 0, 0};
        obb.axes[1] = sy > 1e-8f ? mul3(rawY, 1.f / sy) : Vec3{0, 1, 0};
        obb.axes[2] = sz > 1e-8f ? mul3(rawZ, 1.f / sz) : Vec3{0, 0, 1};
        obb.halfExtents = {localH.x * sx, localH.y * sy, localH.z * sz};
        obb.isMotorAxle = isMotorAxleName(o->name, low);
        obb.passthru = isPassthruName(o->name, low, obb.isMotorAxle);
        out.push_back(obb);
    }
    return out;
}

bool rayIntersectsObb(const Vec3& rayOrig, const Vec3& rayDir, const Obb& obb, float& outT) {
    float tMin = 0.f;
    float tMax = 1e9f;
    const Vec3 p = sub3(obb.center, rayOrig);
    const float he[3] = {obb.halfExtents.x, obb.halfExtents.y, obb.halfExtents.z};
    for (int i = 0; i < 3; ++i) {
        const float e = dot3(obb.axes[i], p);
        const float f = dot3(obb.axes[i], rayDir);
        if (std::fabs(f) > 1e-6f) {
            float t1 = (e + he[i]) / f;
            float t2 = (e - he[i]) / f;
            if (t1 > t2) std::swap(t1, t2);
            tMin = std::max(tMin, t1);
            tMax = std::min(tMax, t2);
            if (tMin > tMax || tMax < 0.f) return false;
        } else if (-e - he[i] > 0.f || -e + he[i] < 0.f) {
            return false;
        }
    }
    outT = tMin >= 0.f ? tMin : tMax;
    return outT >= 0.f;
}

namespace {
bool obbsWithinMaxSphere(const std::vector<Obb>& obbs, const MaxSphereBounds& ms) {
    if (!ms.valid) return true;
    constexpr float kTol = 0.02f;
    for (const Obb& obb : obbs) {
        if (obb.isMotorAxle) continue;
        for (int sx : {-1, 1}) {
            for (int sy : {-1, 1}) {
                for (int sz : {-1, 1}) {
                    const Vec3 c = add3(
                        obb.center,
                        add3(mul3(obb.axes[0], obb.halfExtents.x * static_cast<float>(sx)),
                             add3(mul3(obb.axes[1], obb.halfExtents.y * static_cast<float>(sy)),
                                  mul3(obb.axes[2], obb.halfExtents.z * static_cast<float>(sz)))));
                    if (c.x < ms.minPt.x - kTol || c.x > ms.maxPt.x + kTol ||
                        c.z < ms.minPt.z - kTol || c.z > ms.maxPt.z + kTol ||
                        c.y > ms.maxPt.y + kTol) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

bool mountPointOnChassisFootprint(const BotComponent& chassisComp, const Vec3& posXZ, float heightM) {
    if (chassisComp.bottomPlate.size() < 3) return true;
    std::vector<Vec3> botW;
    botW.reserve(chassisComp.bottomPlate.size());
    for (const BotPoint2& bp : chassisComp.bottomPlate)
        botW.push_back(ra2::chassis::bpToWorld(bp, 0.f));
    if (pointInPolygonXZ(posXZ.x, posXZ.z, botW)) return true;
    if (chassisComp.topPlate.size() == chassisComp.bottomPlate.size()) {
        const float chH = chassisComp.chassisHeight > 0.f ? chassisComp.chassisHeight : ra2::chassis::kDefaultHeightM;
        std::vector<Vec3> topW;
        topW.reserve(chassisComp.topPlate.size());
        for (const BotPoint2& tp : chassisComp.topPlate)
            topW.push_back(ra2::chassis::bpToWorld(tp, chH));
        if (pointInPolygonXZ(posXZ.x, posXZ.z, topW)) return true;
        const float t = std::clamp(heightM / std::max(chH, 0.01f), 0.f, 1.f);
        std::vector<Vec3> slicePoly(botW.size());
        for (size_t i = 0; i < botW.size(); ++i) {
            slicePoly[i] = {
                botW[i].x + (topW[i].x - botW[i].x) * t,
                heightM,
                botW[i].z + (topW[i].z - botW[i].z) * t,
            };
        }
        if (pointInPolygonXZ(posXZ.x, posXZ.z, slicePoly)) return true;
    }
    return false;
}

bool mountPointInsideChassisSlice(const BotComponent& chassisComp, const Vec3& posXZ, float heightM) {
    if (chassisComp.bottomPlate.size() < 3) return true;
    std::vector<Vec3> botW;
    botW.reserve(chassisComp.bottomPlate.size());
    for (const BotPoint2& bp : chassisComp.bottomPlate)
        botW.push_back(ra2::chassis::bpToWorld(bp, 0.f));
    if (chassisComp.topPlate.size() == chassisComp.bottomPlate.size()) {
        const float chH = chassisComp.chassisHeight > 0.f ? chassisComp.chassisHeight : ra2::chassis::kDefaultHeightM;
        std::vector<Vec3> topW;
        topW.reserve(chassisComp.topPlate.size());
        for (const BotPoint2& tp : chassisComp.topPlate)
            topW.push_back(ra2::chassis::bpToWorld(tp, chH));
        const float t = std::clamp(heightM / std::max(chH, 0.01f), 0.f, 1.f);
        std::vector<Vec3> slicePoly(botW.size());
        for (size_t i = 0; i < botW.size(); ++i) {
            slicePoly[i] = {
                botW[i].x + (topW[i].x - botW[i].x) * t,
                heightM,
                botW[i].z + (topW[i].z - botW[i].z) * t,
            };
        }
        return pointInPolygonXZ(posXZ.x, posXZ.z, slicePoly);
    }
    return pointInPolygonXZ(posXZ.x, posXZ.z, botW);
}

}  // namespace

MaxSphereBounds loadMaxSphereBounds(const std::string& assetsDir) {
    namespace fs = std::filesystem;
    MaxSphereBounds out;
    if (assetsDir.empty()) return out;
    std::error_code ec;
    fs::path gmfPath = fs::path(assetsDir) / "max_sphere.gmf";
    if (!fs::is_regular_file(gmfPath, ec)) {
        gmfPath = fs::path(assetsDir) / "maxsphere.gmf";
        if (!fs::is_regular_file(gmfPath, ec)) return out;
    }
    try {
        const GmfModel model = loadGmfFile(gmfPath.string());
        Vec3 mn{1e9f, 1e9f, 1e9f}, mx{-1e9f, -1e9f, -1e9f};
        bool anyVert = false;
        for (const GmfObject& o : model.objects) {
            if ((o.type != 2 && o.type != 24) || o.mesh.verts.empty()) continue;
            for (const Vec3& v : o.mesh.verts) {
                const Vec3 w = transformPt(o.tm, v);
                mn = {std::min(mn.x, w.x), std::min(mn.y, w.y), std::min(mn.z, w.z)};
                mx = {std::max(mx.x, w.x), std::max(mx.y, w.y), std::max(mx.z, w.z)};
                anyVert = true;
            }
        }
        if (anyVert) {
            out.valid = true;
            out.minPt = mn;
            out.maxPt = mx;
            const float hx = 0.5f * (mx.x - mn.x);
            const float hz = 0.5f * (mx.z - mn.z);
            out.halfExtentXZ = std::max(hx, hz);
            out.boundingRadiusXZ = std::hypot(hx, hz);
        }
    } catch (...) {
    }
    return out;
}

int defaultRumbleClearanceTenthsFromMaxSphere(const MaxSphereBounds& ms) {
    const float r = ms.valid ? ms.halfExtentXZ : 1.5f;
    return std::clamp(static_cast<int>(std::lround(r * 10.f)), 5, 100);
}

int componentChainDepth(const Bot& bot, int compIdx) {
    const int n = static_cast<int>(bot.components.size());
    int depth = 0;
    int cur = compIdx;
    while (cur > 0 && cur < n && depth < 64) {
        ++depth;
        cur = bot.components[static_cast<size_t>(cur)].parent;
    }
    return depth;
}

PlacementValidation validateComponentPlacement(const Bot& bot,
                                               const AssembledBot& assembled,
                                               const BotComponent& candidate,
                                               const GmfModel& candModel,
                                               const ComponentCatalog& catalog,
                                               bool componentFreedom,
                                               const MaxSphereBounds* maxSphere) {
    static constexpr const char* kIntersectMsg =
        "Components should not intersect the chassis or other components.";

    if (candidate.type == "ControlBoard") {
        for (const BotComponent& bc : bot.components) {
            if (bc.type == "ControlBoard") {
                return {false, "Your robot already has a Control Board."};
            }
        }
    }

    if (candidate.parent <= 0) {
        const GmfObject* ownAp = candModel.attachPoint(candidate.mount);
        if (!ownAp || !canAttachToChassis(parseAttachFlags(ownAp->attachKind), componentFreedom)) {
            return {false, "This component must be attached to a compatible attachment point."};
        }
    } else if (!componentFreedom) {
        const GmfObject* ownAp = candModel.attachPoint(candidate.mount);
        const PlacedPart* parentPart = findPlacedPart(assembled, candidate.parent);
        const GmfObject* parentAp = (parentPart && parentPart->model)
            ? parentPart->model->attachPoint(candidate.parentMount)
            : nullptr;
        if (!ownAp || !parentAp ||
            !attachPointsCompatible(parseAttachFlags(parentAp->attachKind),
                                    parseAttachFlags(ownAp->attachKind), false)) {
            return {false, "This component must be attached to a compatible attachment point."};
        }
    }

    if (componentFreedom) {
        if (candidate.parent <= 0) {
            const BotComponent* chassisComp = nullptr;
            for (const BotComponent& bc : bot.components) {
                if (bc.type == "Chassis") { chassisComp = &bc; break; }
            }
            if (chassisComp && !mountPointOnChassisFootprint(*chassisComp, candidate.pos, candidate.height)) {
                return {false, "Chassis-mounted components must be placed on the chassis."};
            }
        }
        return {true, {}};
    }

    const ComponentStats* candStats = catalog.statsFor(candidate.file);
    const float curMass = computeBotTotalMassKg(bot, assembled, catalog);
    const float candMass = computeGmfComponentMassKg(candModel, candStats);
    if (curMass + candMass > kMaxRobotMassKg + 1e-3f) {
        return {false, kOverweightAlertMsg};
    }

    if (componentChainDepth(bot, candidate.parent) + 1 > kMaxChainDepth) {
        return {false, "Cannot attach more than 7 components in a single chain."};
    }

    const bool candIsSmartZone = isSmartZoneComponent(candidate, catalog);
    const Mat4 candWorld = computeCandidateWorld(bot, assembled, candidate, candModel, catalog);
    const std::vector<Obb> candObbs = extractComponentObbs(candModel, candWorld, nullptr, candStats);
    if (maxSphere && maxSphere->valid && !candIsSmartZone && !obbsWithinMaxSphere(candObbs, *maxSphere)) {
        return {false, kMaxSphereAlertMsg};
    }

    // Find chassis component.
    const BotComponent* chassisComp = nullptr;
    for (const BotComponent& bc : bot.components) {
        if (bc.type == "Chassis") { chassisComp = &bc; break; }
    }

    if (chassisComp) {
        const float chH = chassisComp->chassisHeight > 0.f ? chassisComp->chassisHeight : ra2::chassis::kDefaultHeightM;
        const bool hasPolys = chassisComp->bottomPlate.size() >= 3 &&
                              chassisComp->topPlate.size() == chassisComp->bottomPlate.size();

        if (candidate.parent <= 0) {
            // Even passthru chassis-mounted components (e.g. Multi-Extenders) must anchor inside the chassis.
            if (candidate.height < -0.015f || candidate.height > chH + 0.006f) {
                return {false, kIntersectMsg};
            }
            if (!mountPointInsideChassisSlice(*chassisComp, candidate.pos, candidate.height)) {
                return {false, "Chassis-mounted components must be placed on the chassis."};
            }
            if (!candObbs.empty()) {
                // Chassis-mounted component must stay inside the extruded chassis envelope (floor, sloped walls, roof).
                std::vector<Vec3> botW, topW;
                if (hasPolys) {
                    botW.reserve(chassisComp->bottomPlate.size());
                    topW.reserve(chassisComp->topPlate.size());
                    for (const BotPoint2& bp : chassisComp->bottomPlate)
                        botW.push_back(ra2::chassis::bpToWorld(bp, 0.f));
                    for (const BotPoint2& tp : chassisComp->topPlate)
                        topW.push_back(ra2::chassis::bpToWorld(tp, chH));
                }
                const float shrink = 0.008f;
                for (const Obb& obb : candObbs) {
                    if (obb.passthru || obb.isMotorAxle) continue;
                    const float hx = std::max(0.001f, obb.halfExtents.x - shrink);
                    const float hy = std::max(0.001f, obb.halfExtents.y - shrink);
                    const float hz = std::max(0.001f, obb.halfExtents.z - shrink);
                    std::vector<Vec3> slicePoly(botW.size());
                    for (int sx : {-1, 1}) {
                        for (int sy : {-1, 1}) {
                            for (int sz : {-1, 1}) {
                                const Vec3 corner = add3(
                                    obb.center,
                                    add3(mul3(obb.axes[0], hx * static_cast<float>(sx)),
                                         add3(mul3(obb.axes[1], hy * static_cast<float>(sy)),
                                              mul3(obb.axes[2], hz * static_cast<float>(sz)))));
                                if (corner.y < -0.015f || corner.y > chH + 0.006f) {
                                    return {false, kIntersectMsg};
                                }
                                if (hasPolys) {
                                    const float t = std::clamp(corner.y / std::max(chH, 0.01f), 0.f, 1.f);
                                    for (size_t i = 0; i < botW.size(); ++i) {
                                        slicePoly[i] = {
                                            botW[i].x + (topW[i].x - botW[i].x) * t,
                                            corner.y,
                                            botW[i].z + (topW[i].z - botW[i].z) * t,
                                        };
                                    }
                                    if (!pointInPolygonXZ(corner.x, corner.z, slicePoly)) {
                                        return {false, kIntersectMsg};
                                    }
                                }
                            }
                        }
                    }
                }
            }
        } else if (!candObbs.empty() && chassisComp->hasMesh && !chassisComp->mesh.indices.empty()) {
            // Component-mounted parts may sit outside on passthru axles/extenders, but solid bodies must not cut chassis walls.
            const BotMesh& cm = chassisComp->mesh;
            for (const Obb& obb : candObbs) {
                if (obb.passthru || obb.isMotorAxle) continue;
                for (size_t ti = 0; ti + 2 < cm.indices.size(); ti += 3) {
                    const int i0 = cm.indices[ti], i1 = cm.indices[ti + 1], i2 = cm.indices[ti + 2];
                    if (i0 < 0 || i1 < 0 || i2 < 0) continue;
                    const size_t nv = cm.points.size();
                    if (static_cast<size_t>(i0) >= nv || static_cast<size_t>(i1) >= nv || static_cast<size_t>(i2) >= nv) continue;
                    if (obbIntersectsTriangle(obb, cm.points[i0], cm.points[i1], cm.points[i2], 0.008f)) {
                        return {false, kIntersectMsg};
                    }
                }
            }
        }
    }

    // Component-vs-component intersection check.
    if (!candIsSmartZone && !candObbs.empty()) {
        for (const PlacedPart& p : assembled.parts) {
            if (p.componentIndex < 1 || !p.model) continue;
            if (p.componentIndex >= static_cast<int>(bot.components.size())) continue;
            const BotComponent& oc = bot.components[p.componentIndex];
            if (isSmartZoneComponent(oc, catalog)) continue;
            const ComponentStats* otherStats = catalog.statsFor(oc.file);
            const std::vector<Obb> otherObbs = extractComponentObbs(*p.model, p.world, &p, otherStats);
            const bool isParent = (p.componentIndex == candidate.parent);
            const float margin = isParent ? 0.022f : 0.008f;
            for (const Obb& a : candObbs) {
                if (a.isMotorAxle || (isParent && a.passthru)) continue;
                for (const Obb& b : otherObbs) {
                    if (b.isMotorAxle || (isParent && b.passthru)) continue;
                    if (obbsOverlap(a, b, margin)) {
                        return {false, kIntersectMsg};
                    }
                }
            }
        }
    }

    return {true, {}};
}

int removeComponentSubtree(Bot& bot, int compIdx) {
    const int n = static_cast<int>(bot.components.size());
    if (compIdx <= 0 || compIdx >= n) return 0;

    std::unordered_set<int> removed;
    std::queue<int> q;
    removed.insert(compIdx);
    q.push(compIdx);
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        for (int i = 1; i < n; ++i) {
            if (bot.components[i].parent == cur && removed.insert(i).second) {
                q.push(i);
            }
        }
    }

    std::vector<int> oldToNew(n, -1);
    std::vector<BotComponent> kept;
    kept.reserve(n - removed.size());
    for (int i = 0; i < n; ++i) {
        if (removed.count(i)) continue;
        oldToNew[i] = static_cast<int>(kept.size());
        kept.push_back(std::move(bot.components[i]));
    }
    for (size_t i = 1; i < kept.size(); ++i) {
        const int oldPar = kept[i].parent;
        if (oldPar >= 0 && oldPar < n && oldToNew[oldPar] >= 0) {
            kept[i].parent = oldToNew[oldPar];
        } else {
            kept[i].parent = 0;
            kept[i].parentMount = 0;
        }
    }
    bot.components = std::move(kept);

    std::vector<BotLink> keptLinks;
    keptLinks.reserve(bot.links.size());
    for (BotLink l : bot.links) {
        if (l.component >= 0 && l.component < n && oldToNew[l.component] >= 0) {
            l.component = oldToNew[l.component];
            keptLinks.push_back(std::move(l));
        }
    }
    bot.links = std::move(keptLinks);
    return static_cast<int>(removed.size());
}

std::vector<int> collectComponentSubtree(const Bot& bot, int rootCompIdx) {
    std::vector<int> order;
    const int n = static_cast<int>(bot.components.size());
    if (rootCompIdx <= 0 || rootCompIdx >= n) return order;
    std::unordered_set<int> seen;
    std::queue<int> q;
    seen.insert(rootCompIdx);
    q.push(rootCompIdx);
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        order.push_back(cur);
        for (int i = 1; i < n; ++i) {
            if (bot.components[i].parent == cur && seen.insert(i).second) {
                q.push(i);
            }
        }
    }
    return order;
}

ComponentGizmoFrame computeComponentGizmoFrame(const Bot& bot,
                                               const AssembledBot& assembled,
                                               int compIdx,
                                               const ComponentCatalog* catalog) {
    ComponentGizmoFrame frame;
    if (compIdx <= 0 || compIdx >= static_cast<int>(bot.components.size())) return frame;
    const BotComponent& comp = bot.components[static_cast<size_t>(compIdx)];
    const PlacedPart* parentPart = (comp.parent > 0 && comp.parent < static_cast<int>(bot.components.size()))
        ? findPlacedPart(assembled, comp.parent)
        : nullptr;
    const bool onChassis = !parentPart || !parentPart->model;
    Mat4 target;
    if (onChassis) {
        frame.canTranslate = true;
        frame.origin = {comp.pos.x, comp.pos.y + comp.height, comp.pos.z};
        target = fromQuat(comp.quat[0], comp.quat[1], comp.quat[2], comp.quat[3]) * translation(frame.origin);
    } else {
        frame.canTranslate = false;
        const GmfObject* pp = parentPart->model->attachPoint(comp.parentMount);
        const std::string parentMaster = catalog
            ? catalog->masterFor(bot.components[comp.parent].file)
            : std::string{};
        target = computeChildTargetTm(
            *parentPart->model,
            parentMaster,
            pp,
            parentPart->hingeHost,
            parentPart->hingeDelta,
            parentPart->world,
            comp.pos,
            comp.quat);
        frame.origin = {target.m[3][0], target.m[3][1], target.m[3][2]};
    }
    frame.rotAxis = norm3({-target.m[2][0], -target.m[2][1], -target.m[2][2]});
    frame.subtreeCount = static_cast<int>(collectComponentSubtree(bot, compIdx).size());
    frame.valid = true;
    return frame;
}

SubtreeTransformPreview computeSubtreeTransformPreview(
    const Bot& bot,
    const AssembledBot& origAssembled,
    int rootCompIdx,
    Vec3 newPosXZ,
    float newHeightM,
    float newAngleDeg,
    const ComponentCatalog& catalog,
    float angleStepDeg,
    bool componentFreedom,
    const MaxSphereBounds* maxSphere) {
    static constexpr const char* kIntersectMsg =
        "Components should not intersect the chassis or other components.";

    SubtreeTransformPreview preview;
    const int n = static_cast<int>(bot.components.size());
    if (rootCompIdx <= 0 || rootCompIdx >= n) {
        preview.alert = "Invalid component selected.";
        return preview;
    }
    if (!std::isfinite(newPosXZ.x) || !std::isfinite(newPosXZ.z) ||
        !std::isfinite(newHeightM) || !std::isfinite(newAngleDeg)) {
        preview.alert = "Coordinates and angle must be finite numbers.";
        return preview;
    }

    preview.subtreeIndices = collectComponentSubtree(bot, rootCompIdx);
    preview.partDeltas.resize(static_cast<size_t>(n));
    std::unordered_set<int> subtreeSet(preview.subtreeIndices.begin(), preview.subtreeIndices.end());

    // Build lightweight copy without chassisTga/thumbTga bytes (zero disk I/O).
    Bot trialBot;
    trialBot.components.reserve(bot.components.size());
    for (const BotComponent& c : bot.components) {
        BotComponent cp = c;
        cp.chassisTga.clear();
        trialBot.components.push_back(std::move(cp));
    }

    const BotComponent* chassisComp = nullptr;
    for (const BotComponent& bc : bot.components) {
        if (bc.type == "Chassis") { chassisComp = &bc; break; }
    }
    const float chH = (chassisComp && chassisComp->chassisHeight > 0.f)
        ? chassisComp->chassisHeight : ra2::chassis::kDefaultHeightM;

    const float wrappedDeg = wrapAngleDeg360(ra2::chassis::snapAngleDeg(newAngleDeg, angleStepDeg));
    BotComponent& rootComp = trialBot.components[static_cast<size_t>(rootCompIdx)];
    const bool onChassis = (rootComp.parent <= 0);
    if (onChassis) {
        if (!componentFreedom) {
            if (newHeightM < -0.001f || newHeightM > chH + 0.001f) {
                preview.alert = kIntersectMsg;
                preview.appliedPosXZ = {newPosXZ.x, 0.f, newPosXZ.z};
                preview.appliedHeightM = newHeightM;
                preview.appliedAngleDeg = wrappedDeg;
                return preview;
            }
            const float clampedH = std::clamp(newHeightM, 0.f, chH);
            rootComp.pos = {newPosXZ.x, 0.f, newPosXZ.z};
            rootComp.height = clampedH;
            preview.appliedPosXZ = rootComp.pos;
            preview.appliedHeightM = clampedH;
        } else {
            rootComp.pos = {newPosXZ.x, 0.f, newPosXZ.z};
            rootComp.height = newHeightM;
            preview.appliedPosXZ = rootComp.pos;
            preview.appliedHeightM = newHeightM;
        }
    } else {
        preview.appliedPosXZ = rootComp.pos;
        preview.appliedHeightM = rootComp.height;
    }
    rootComp.angle = wrappedDeg * kDegToRad;
    preview.appliedAngleDeg = wrappedDeg;

    AssembledBot trialAsm = origAssembled;
    auto findPartMut = [&](int idx) -> PlacedPart* {
        for (PlacedPart& p : trialAsm.parts) {
            if (p.componentIndex == idx) return &p;
        }
        return nullptr;
    };

    // Recompute worlds in BFS (parent-before-child) order.
    for (int idx : preview.subtreeIndices) {
        PlacedPart* pp = findPartMut(idx);
        const PlacedPart* origPp = findPlacedPart(origAssembled, idx);
        if (!pp || !origPp || !pp->model) continue;
        const BotComponent& tc = trialBot.components[static_cast<size_t>(idx)];
        pp->world = computeCandidateWorld(trialBot, trialAsm, tc, *pp->model, catalog);
        if (tc.hasBurstLimits && !pp->model->hinges.empty()) {
            const GmfHinge& h = pp->model->hinges[0];
            pp->hingeHost = h.b2;
            pp->hingeDelta = computeBurstHingeDelta(*pp->model, h, pp->world, tc.burstStart);
        } else if (tc.type == "SpinMotor" && !pp->model->hinges.empty()) {
            const GmfHinge& h = pp->model->hinges[0];
            Mat4 gDelta;
            if (computeLimitedMotorGravityDelta(*pp->model, h, pp->world, gDelta)) {
                pp->hingeHost = h.b2;
                pp->hingeDelta = gDelta;
            } else {
                pp->hingeHost.clear();
                pp->hingeDelta = Mat4{};
            }
        } else {
            pp->hingeHost.clear();
            pp->hingeDelta = Mat4{};
        }
        preview.partDeltas[static_cast<size_t>(idx)] = inverseAffine(origPp->world) * pp->world;
    }

    if (componentFreedom) {
        preview.valid = true;
        preview.alert.clear();
        return preview;
    }

    // Validate every component in the moved subtree against chassis + non-subtree components.
    bool ok = true;
    std::string alertMsg;

    std::vector<Vec3> botW, topW;
    const bool hasPolys = chassisComp && chassisComp->bottomPlate.size() >= 3 &&
                          chassisComp->topPlate.size() == chassisComp->bottomPlate.size();
    if (hasPolys) {
        botW.reserve(chassisComp->bottomPlate.size());
        topW.reserve(chassisComp->topPlate.size());
        for (const BotPoint2& bp : chassisComp->bottomPlate)
            botW.push_back(ra2::chassis::bpToWorld(bp, 0.f));
        for (const BotPoint2& tp : chassisComp->topPlate)
            topW.push_back(ra2::chassis::bpToWorld(tp, chH));
    }

    // Precompute non-subtree OBBs once.
    struct OtherEntry { int idx; bool isSmartZone; std::vector<Obb> obbs; };
    std::vector<OtherEntry> others;
    for (const PlacedPart& op : origAssembled.parts) {
        if (op.componentIndex < 1 || !op.model || subtreeSet.count(op.componentIndex)) continue;
        if (op.componentIndex >= n) continue;
        const BotComponent& oc = bot.components[static_cast<size_t>(op.componentIndex)];
        if (isSmartZoneComponent(oc, catalog)) continue;
        const ComponentStats* ost = catalog.statsFor(oc.file);
        others.push_back({op.componentIndex, false, extractComponentObbs(*op.model, op.world, &op, ost)});
    }

    for (int idx : preview.subtreeIndices) {
        const PlacedPart* pp = findPlacedPart(trialAsm, idx);
        if (!pp || !pp->model) continue;
        const BotComponent& tc = trialBot.components[static_cast<size_t>(idx)];
        const ComponentStats* cst = catalog.statsFor(tc.file);
        const std::vector<Obb> candObbs = extractComponentObbs(*pp->model, pp->world, pp, cst);
        const bool isSz = isSmartZoneComponent(tc, catalog);

        if (maxSphere && maxSphere->valid && !isSz && !obbsWithinMaxSphere(candObbs, *maxSphere)) {
            ok = false;
            alertMsg = kMaxSphereAlertMsg;
            break;
        }

        if (chassisComp) {
            if (tc.parent <= 0) {
                if (!mountPointInsideChassisSlice(*chassisComp, tc.pos, tc.height)) {
                    ok = false;
                    alertMsg = "Chassis-mounted components must be placed on the chassis.";
                    break;
                }
                if (!candObbs.empty()) {
                    const float shrink = 0.008f;
                    std::vector<Vec3> slicePoly(botW.size());
                    for (const Obb& obb : candObbs) {
                        if (obb.passthru || obb.isMotorAxle) continue;
                        const float hx = std::max(0.001f, obb.halfExtents.x - shrink);
                        const float hy = std::max(0.001f, obb.halfExtents.y - shrink);
                        const float hz = std::max(0.001f, obb.halfExtents.z - shrink);
                        for (int sx : {-1, 1}) {
                            for (int sy : {-1, 1}) {
                                for (int sz : {-1, 1}) {
                                    const Vec3 corner = add3(
                                        obb.center,
                                        add3(mul3(obb.axes[0], hx * static_cast<float>(sx)),
                                             add3(mul3(obb.axes[1], hy * static_cast<float>(sy)),
                                                  mul3(obb.axes[2], hz * static_cast<float>(sz)))));
                                    if (corner.y < -0.015f || corner.y > chH + 0.006f) {
                                        ok = false; alertMsg = kIntersectMsg; break;
                                    }
                                    if (hasPolys) {
                                        const float t = std::clamp(corner.y / std::max(chH, 0.01f), 0.f, 1.f);
                                        for (size_t i = 0; i < botW.size(); ++i) {
                                            slicePoly[i] = {
                                                botW[i].x + (topW[i].x - botW[i].x) * t,
                                                corner.y,
                                                botW[i].z + (topW[i].z - botW[i].z) * t,
                                            };
                                        }
                                        if (!pointInPolygonXZ(corner.x, corner.z, slicePoly)) {
                                            ok = false; alertMsg = kIntersectMsg; break;
                                        }
                                    }
                                }
                                if (!ok) break;
                            }
                            if (!ok) break;
                        }
                        if (!ok) break;
                    }
                }
            } else if (!candObbs.empty() && chassisComp->hasMesh && !chassisComp->mesh.indices.empty()) {
                const BotMesh& cm = chassisComp->mesh;
                for (const Obb& obb : candObbs) {
                    if (obb.passthru || obb.isMotorAxle) continue;
                    for (size_t ti = 0; ti + 2 < cm.indices.size(); ti += 3) {
                        const int i0 = cm.indices[ti], i1 = cm.indices[ti + 1], i2 = cm.indices[ti + 2];
                        if (i0 < 0 || i1 < 0 || i2 < 0) continue;
                        const size_t nv = cm.points.size();
                        if (static_cast<size_t>(i0) >= nv || static_cast<size_t>(i1) >= nv || static_cast<size_t>(i2) >= nv) continue;
                        if (obbIntersectsTriangle(obb, cm.points[i0], cm.points[i1], cm.points[i2], 0.008f)) {
                            ok = false; alertMsg = kIntersectMsg; break;
                        }
                    }
                    if (!ok) break;
                }
            }
        }
        if (!ok) break;

        if (!isSz && !candObbs.empty()) {
            for (const OtherEntry& oe : others) {
                const bool isParent = (oe.idx == tc.parent);
                const float margin = isParent ? 0.022f : 0.008f;
                for (const Obb& a : candObbs) {
                    if (a.isMotorAxle || (isParent && a.passthru)) continue;
                    for (const Obb& b : oe.obbs) {
                        if (b.isMotorAxle || (isParent && b.passthru)) continue;
                        if (obbsOverlap(a, b, margin)) {
                            ok = false; alertMsg = kIntersectMsg; break;
                        }
                    }
                    if (!ok) break;
                }
                if (!ok) break;
            }
        }
        if (!ok) break;
    }

    preview.valid = ok;
    preview.alert = ok ? std::string{} : alertMsg;
    return preview;
}

bool tryTransformComponentSubtree(Bot& bot,
                                  const AssembledBot& origAssembled,
                                  int rootCompIdx,
                                  Vec3 newPosXZ,
                                  float newHeightM,
                                  float newAngleDeg,
                                  const ComponentCatalog& catalog,
                                  float angleStepDeg,
                                  std::string* outReason,
                                  bool componentFreedom,
                                  const MaxSphereBounds* maxSphere) {
    const SubtreeTransformPreview pv = computeSubtreeTransformPreview(
        bot, origAssembled, rootCompIdx, newPosXZ, newHeightM, newAngleDeg, catalog, angleStepDeg, componentFreedom, maxSphere);
    if (!pv.valid) {
        if (outReason) *outReason = pv.alert;
        return false;
    }
    BotComponent& rootComp = bot.components[static_cast<size_t>(rootCompIdx)];
    if (rootComp.parent <= 0) {
        rootComp.pos = {pv.appliedPosXZ.x, 0.f, pv.appliedPosXZ.z};
        rootComp.height = pv.appliedHeightM;
    }
    rootComp.angle = pv.appliedAngleDeg * kDegToRad;
    return true;
}

Vec3 computeChassisCenterXZ(const Bot& bot) {
    if (bot.components.empty() || bot.components[0].type != "Chassis") return {0.f, 0.f, 0.f};
    const auto& bp = bot.components[0].bottomPlate;
    if (bp.size() < 3) return {0.f, 0.f, 0.f};
    float minX = 1e9f, maxX = -1e9f, minZ = 1e9f, maxZ = -1e9f;
    for (const BotPoint2& pt : bp) {
        const Vec3 w = ra2::chassis::bpToWorld(pt, 0.f);
        minX = std::min(minX, w.x); maxX = std::max(maxX, w.x);
        minZ = std::min(minZ, w.z); maxZ = std::max(maxZ, w.z);
    }
    return {0.5f * (minX + maxX), 0.f, 0.5f * (minZ + maxZ)};
}

MirroredPlacementGroup buildAndValidateMirroredPlacement(
    const Bot& bot,
    const AssembledBot& assembled,
    const BotComponent& primary,
    const GmfModel& candModel,
    const ComponentCatalog& catalog,
    bool mirrorX,
    bool mirrorZ,
    float angleStepDeg,
    bool componentFreedom,
    const MaxSphereBounds* maxSphere) {
    static constexpr const char* kIntersectMsg =
        "Components should not intersect the chassis or other components.";

    MirroredPlacementGroup group;
    struct Reflect { bool mx; bool mz; };
    std::vector<Reflect> patterns;
    patterns.push_back({false, false});
    if (mirrorX) patterns.push_back({true, false});
    if (mirrorZ) patterns.push_back({false, true});
    if (mirrorX && mirrorZ) patterns.push_back({true, true});

    const Vec3 center = computeChassisCenterXZ(bot);
    const float baseDeg = primary.angle * (180.f / kPi);
    const ComponentStats* candStats = catalog.statsFor(primary.file);
    const bool candIsSmartZone = isSmartZoneComponent(primary, catalog);

    if (primary.parent <= 0) {
        const Mat4 primWorld = computeCandidateWorld(bot, assembled, primary, candModel, catalog);
        bool hasOutwardDir = false;
        float outDx = 0.f, outDz = 0.f;
        int bestPriority = 99;
        for (const AttachPointInfo& ap : listAttachPoints(candModel)) {
            if (ap.id == primary.mount) continue;
            int priority = 2;
            if (ap.flags & kAttachAxleM) priority = 0;
            else if (ap.flags & kAttachGenericM) priority = 1;
            if (priority >= bestPriority) continue;

            const Vec3 wn = transformDir(primWorld, ap.localNormal);
            float dx = wn.x, dz = wn.z;
            if (std::hypot(dx, dz) <= 0.1f) {
                const Vec3 wp = transformPt(primWorld, ap.localPos);
                const float ox = wp.x - primary.pos.x;
                const float oz = wp.z - primary.pos.z;
                if (std::hypot(ox, oz) <= 0.02f) continue;
                dx = ox;
                dz = oz;
            }
            bestPriority = priority;
            hasOutwardDir = true;
            outDx = dx;
            outDz = dz;
            if (bestPriority == 0) break;
        }

        for (const Reflect& r : patterns) {
            const Vec3 posXZ{
                r.mx ? (2.f * center.x - primary.pos.x) : primary.pos.x,
                0.f,
                r.mz ? (2.f * center.z - primary.pos.z) : primary.pos.z,
            };
            float rotDeg = baseDeg;
            if (r.mx || r.mz) {
                if (hasOutwardDir) {
                    const float wantX = r.mx ? -outDx : outDx;
                    const float wantZ = r.mz ? -outDz : outDz;
                    const float deltaDeg =
                        (std::atan2(wantZ, -wantX) - std::atan2(outDz, -outDx)) * (180.f / kPi);
                    rotDeg = baseDeg + deltaDeg;
                } else {
                    // True mirroring isn't supported by RA2, so single-axis reflections rotate 180 deg;
                    // reflecting both axes rotates 360 deg (identity).
                    rotDeg = baseDeg + ((r.mx != r.mz) ? 180.f : 0.f);
                }
            }
            BotComponent c = makeChassisPlacement(primary.type, primary.file, primary.mount,
                                                  posXZ, primary.height, rotDeg, angleStepDeg);
            if (primary.hasBurstLimits) {
                c.hasBurstLimits = true;
                c.burstStart = primary.burstStart;
                c.burstEnd = primary.burstEnd;
            }
            if (!primary.smartZoneName.empty()) c.smartZoneName = primary.smartZoneName;

            MirroredPlacementItem item;
            item.comp = std::move(c);
            item.world = computeCandidateWorld(bot, assembled, item.comp, candModel, catalog);
            item.validation = validateComponentPlacement(bot, assembled, item.comp, candModel, catalog, componentFreedom, maxSphere);
            group.items.push_back(std::move(item));
        }
    } else {
        // Host-attached component: mirror the primary host AP world position and match open compatible host slots.
        Vec3 hPos{0.f, 0.f, 0.f};
        bool foundPrimaryHost = false;
        if (const PlacedPart* pp = findPlacedPart(assembled, primary.parent); pp && pp->model) {
            if (const GmfObject* ap = pp->model->attachPoint(primary.parentMount)) {
                const Mat4 ow = computeParentAttachTm(
                    *pp->model, catalog.masterFor(bot.components[primary.parent].file),
                    ap, pp->hingeHost, pp->hingeDelta) * pp->world;
                hPos = {ow.m[3][0], ow.m[3][1], ow.m[3][2]};
                foundPrimaryHost = true;
            }
        }
        std::uint32_t childFlags = kAttachNone;
        if (const GmfObject* ownAp = candModel.attachPoint(primary.mount)) {
            childFlags = parseAttachFlags(ownAp->attachKind);
        }
        const std::vector<HostAttachSlot> openSlots = findCompatibleHostSlots(bot, assembled, childFlags);
        std::vector<std::pair<int, int>> claimed;
        claimed.push_back({primary.parent, primary.parentMount});
        auto isClaimed = [&](int pc, int pm) {
            for (const auto& cl : claimed) {
                if (cl.first == pc && cl.second == pm) return true;
            }
            return false;
        };

        for (size_t pi = 0; pi < patterns.size(); ++pi) {
            const Reflect& r = patterns[pi];
            MirroredPlacementItem item;
            if (pi == 0) {
                item.comp = primary;
                item.world = computeCandidateWorld(bot, assembled, item.comp, candModel, catalog);
                item.validation = validateComponentPlacement(bot, assembled, item.comp, candModel, catalog, componentFreedom);
            } else if (!foundPrimaryHost) {
                item.comp = makeChassisPlacement(primary.type, primary.file, primary.mount,
                                                 {0.f, 0.f, 0.f}, 0.f, baseDeg, angleStepDeg);
                item.world = computeCandidateWorld(bot, assembled, item.comp, candModel, catalog);
                item.validation = {false, "No matching mirrored attachment point found."};
            } else {
                const Vec3 targetPos{
                    r.mx ? (2.f * center.x - hPos.x) : hPos.x,
                    hPos.y,
                    r.mz ? (2.f * center.z - hPos.z) : hPos.z,
                };
                int bestIdx = -1;
                float bestDist = 0.12f;
                for (size_t si = 0; si < openSlots.size(); ++si) {
                    const HostAttachSlot& sl = openSlots[si];
                    if (isClaimed(sl.parentComp, sl.parentMount)) continue;
                    const Vec3 diff = sub3(sl.worldPos, targetPos);
                    const float d = std::sqrt(dot3(diff, diff));
                    if (d < bestDist) {
                        bestDist = d;
                        bestIdx = static_cast<int>(si);
                    }
                }
                if (bestIdx >= 0) {
                    const HostAttachSlot& sl = openSlots[static_cast<size_t>(bestIdx)];
                    claimed.push_back({sl.parentComp, sl.parentMount});
                    item.comp = makeAttachedPlacement(primary.type, primary.file, sl.parentComp,
                                                      sl.parentMount, primary.mount, baseDeg, angleStepDeg);
                    if (primary.hasBurstLimits) {
                        item.comp.hasBurstLimits = true;
                        item.comp.burstStart = primary.burstStart;
                        item.comp.burstEnd = primary.burstEnd;
                    }
                    if (!primary.smartZoneName.empty()) item.comp.smartZoneName = primary.smartZoneName;
                    item.world = computeCandidateWorld(bot, assembled, item.comp, candModel, catalog);
                    item.validation = validateComponentPlacement(bot, assembled, item.comp, candModel, catalog, componentFreedom);
                } else {
                    item.comp = makeChassisPlacement(primary.type, primary.file, primary.mount,
                                                     {targetPos.x, 0.f, targetPos.z}, targetPos.y, baseDeg, angleStepDeg);
                    item.world = computeCandidateWorld(bot, assembled, item.comp, candModel, catalog);
                    item.validation = {false, "No matching mirrored attachment point found."};
                }
            }
            group.items.push_back(std::move(item));
        }
    }

    // Only one Control Board is permitted per robot.
    if (group.items.size() > 1 && primary.type == "ControlBoard") {
        for (auto& it : group.items) {
            it.validation = {false, "Your robot can only have one Control Board."};
        }
    }

    // Combined mass of mirrored placements cannot exceed 800 kg unless Component Freedom is active.
    if (!componentFreedom && group.items.size() > 1) {
        const float curMass = computeBotTotalMassKg(bot, assembled, catalog);
        const float addMass = computeGmfComponentMassKg(candModel, candStats) *
                              static_cast<float>(group.items.size());
        if (curMass + addMass > kMaxRobotMassKg + 1e-3f) {
            for (auto& it : group.items) {
                it.validation = {false, kOverweightAlertMsg};
            }
        }
    }

    // Pairwise self-mirror collision check (prevents placing a component inside its mirrored copy).
    if (!componentFreedom && !candIsSmartZone && group.items.size() > 1) {
        std::vector<std::vector<Obb>> allObbs;
        allObbs.reserve(group.items.size());
        for (const auto& it : group.items) {
            allObbs.push_back(extractComponentObbs(candModel, it.world, nullptr, candStats));
        }
        for (size_t a = 0; a < group.items.size(); ++a) {
            for (size_t b = a + 1; b < group.items.size(); ++b) {
                bool hit = false;
                for (const Obb& oa : allObbs[a]) {
                    if (oa.isMotorAxle) continue;
                    for (const Obb& ob : allObbs[b]) {
                        if (ob.isMotorAxle) continue;
                        if (obbsOverlap(oa, ob, 0.008f)) { hit = true; break; }
                    }
                    if (hit) break;
                }
                if (hit) {
                    group.items[a].validation = {false, kIntersectMsg};
                    group.items[b].validation = {false, kIntersectMsg};
                }
            }
        }
    }

    group.allValid = !group.items.empty();
    for (const auto& it : group.items) {
        if (!it.validation.valid) {
            group.allValid = false;
            if (group.alert.empty()) group.alert = it.validation.alert;
        }
    }
    return group;
}

float computeGmfComponentMassKg(const GmfModel& model, const ComponentStats* stats) {
    return computeComponentMassKg(model,
                                  stats ? stats->masterBody : std::string{},
                                  stats ? stats->massOverride : 0.f);
}

float computeBotTotalMassKg(const Bot& bot,
                            const AssembledBot& assembled,
                            const ComponentCatalog& catalog) {
    float total = 0.f;
    for (const BotComponent& bc : bot.components) {
        if (bc.type == "Chassis") {
            total += (bc.armorWeight > 0.f && bc.surfaceArea > 0.f)
                ? (bc.armorWeight * bc.surfaceArea)
                : 30.f;
        }
    }
    for (const PlacedPart& pp : assembled.parts) {
        if (pp.componentIndex < 1 || !pp.model) continue;
        if (pp.componentIndex >= static_cast<int>(bot.components.size())) continue;
        const ComponentStats* st = catalog.statsFor(bot.components[static_cast<size_t>(pp.componentIndex)].file);
        total += computeGmfComponentMassKg(*pp.model, st);
    }
    return total;
}

bool shouldDrawPlacementDropShadow(const Bot& bot,
                                   const BotComponent& candidate,
                                   float minWorldY) {
    if (candidate.parent > 0) return false;
    if (candidate.height < -0.005f || minWorldY < -0.02f) return false;
    const BotComponent* chassisComp = nullptr;
    for (const BotComponent& bc : bot.components) {
        if (bc.type == "Chassis") { chassisComp = &bc; break; }
    }
    if (!chassisComp || chassisComp->bottomPlate.size() < 3) return false;
    std::vector<Vec3> botW;
    botW.reserve(chassisComp->bottomPlate.size());
    for (const BotPoint2& bp : chassisComp->bottomPlate) {
        botW.push_back(ra2::chassis::bpToWorld(bp, 0.f));
    }
    return pointInPolygonXZ(candidate.pos.x, candidate.pos.z, botW);
}

}  // namespace ra2::placer
