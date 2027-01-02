#include "game/wiring_editor.hpp"
#include "sim/physics_world.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <queue>
#include <set>

namespace ra2::wiring {
namespace {

bool isValidCtrlType(int ctrlType) {
    return ctrlType == kCtrlAnalog || ctrlType == kCtrlSwitch || ctrlType == kCtrlButton;
}

bool isValidCell(int col, int row) {
    return col >= 0 && col < kGridCols && row >= 0 && row < kGridRows;
}

std::string toLowerStr(const std::string& s) {
    std::string out = s;
    for (char& ch : out) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return out;
}

bool ieqStr(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 transformPtLocal(const Mat4& m, Vec3 p) {
    return {
        p.x * m.m[0][0] + p.y * m.m[1][0] + p.z * m.m[2][0] + m.m[3][0],
        p.x * m.m[0][1] + p.y * m.m[1][1] + p.z * m.m[2][1] + m.m[3][1],
        p.x * m.m[0][2] + p.y * m.m[1][2] + p.z * m.m[2][2] + m.m[3][2],
    };
}

Vec3 transformDirLocal(const Mat4& m, Vec3 d) {
    return {
        d.x * m.m[0][0] + d.y * m.m[1][0] + d.z * m.m[2][0],
        d.x * m.m[0][1] + d.y * m.m[1][1] + d.z * m.m[2][1],
        d.x * m.m[0][2] + d.y * m.m[1][2] + d.z * m.m[2][2],
    };
}

Vec3 normalizeLocal(Vec3 v) {
    const float len = std::sqrt(dot3(v, v));
    if (len < 1e-8f) return {0.f, 0.f, 1.f};
    return {v.x / len, v.y / len, v.z / len};
}

bool isMatIdentityLocal(const Mat4& m, float eps = 1e-6f) {
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            const float expected = (r == c) ? 1.f : 0.f;
            if (std::fabs(m.m[r][c] - expected) > eps) return false;
        }
    }
    return true;
}

bool matsCloseLocal(const Mat4& a, const Mat4& b, float eps = 1e-6f) {
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (std::fabs(a.m[r][c] - b.m[r][c]) > eps) return false;
        }
    }
    return true;
}

Mat4 inverseRigidLocal(const Mat4& m) {
    Mat4 inv;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            inv.m[r][c] = m.m[c][r];
        }
    }
    const float tx = m.m[3][0], ty = m.m[3][1], tz = m.m[3][2];
    inv.m[3][0] = -(tx * inv.m[0][0] + ty * inv.m[1][0] + tz * inv.m[2][0]);
    inv.m[3][1] = -(tx * inv.m[0][1] + ty * inv.m[1][1] + tz * inv.m[2][1]);
    inv.m[3][2] = -(tx * inv.m[0][2] + ty * inv.m[1][2] + tz * inv.m[2][2]);
    return inv;
}

float slewToward(float cur, float target, float maxDelta) {
    const float diff = target - cur;
    if (std::fabs(diff) <= maxDelta) return target;
    return cur + (diff > 0.f ? maxDelta : -maxDelta);
}

bool isHelperMeshName(const std::string& nm) {
    const std::string low = toLowerStr(nm);
    return low.find("traction") != std::string::npos ||
           low.find("zone") != std::string::npos ||
           low.find("_sim") != std::string::npos ||
           low.rfind("h_", 0) == 0;
}

std::string sanitizeName(const std::string& raw, int ctrlType) {
    std::string out;
    out.reserve(raw.size());
    for (char ch : raw) {
        if (ch == '\r' || ch == '\n') out.push_back(' ');
        else out.push_back(ch);
    }
    const size_t first = out.find_first_not_of(" \t");
    if (first == std::string::npos) return defaultControlName(ctrlType);
    const size_t last = out.find_last_not_of(" \t");
    out = out.substr(first, last - first + 1);
    if (static_cast<int>(out.size()) > kMaxCtrlNameLen) {
        out.resize(static_cast<size_t>(kMaxCtrlNameLen));
    }
    return out.empty() ? defaultControlName(ctrlType) : out;
}

std::vector<int> normalizeKeys(int ctrlType, const std::vector<int>& keys) {
    const size_t want = (ctrlType == kCtrlAnalog) ? size_t{2} : size_t{1};
    std::vector<int> out(want, 0);
    for (size_t i = 0; i < want && i < keys.size(); ++i) {
        out[i] = std::max(0, keys[i]);
    }
    return out;
}

bool isChildAttachedToMovingBody(const Bot& /*bot*/, const PlacedPart* pPart,
                                 const ComponentStats* pst, const BotComponent& child) {
    if (!pPart || !pPart->model) return false;
    const std::string defaultAttaching = pst ? pst->attachingMesh : std::string{};
    if (!pPart->model->hinges.empty()) {
        const std::string masterBody = pst ? pst->masterBody : std::string{};
        return isAttachPointOnFreeHingeBody(*pPart->model, masterBody, child.parentMount,
                                            pPart->model->hinges[0], defaultAttaching);
    }
    const std::string movingBody = pst ? pst->prismaticBody : std::string{};
    return isAttachPointOnMovingBody(*pPart->model, child.parentMount, movingBody, defaultAttaching);
}

float estimateCompMass(const GmfModel* model, const ComponentStats* st) {
    if (model) {
        const float m = computeComponentMassKg(*model,
                                               st ? st->masterBody : std::string{},
                                               st ? st->massOverride : 0.f);
        if (m > 0.f) return m;
    }
    if (st && st->massOverride > 0.f && std::isfinite(st->massOverride)) return st->massOverride;
    return 2.f;
}

float estimateMovingBodyMass(const GmfModel* model, const std::string& bodyName) {
    if (model && !bodyName.empty()) {
        for (const GmfBodyTm& b : model->allBodies) {
            if (ieqStr(b.name, bodyName) && b.mass > 0.f) return b.mass;
        }
        for (const GmfBody& b : model->bodies) {
            if (ieqStr(b.name, bodyName) && b.mass > 0.f) return b.mass;
        }
    }
    return 0.5f;
}

bool computePartWorldBounds(const PlacedPart* part, Vec3& outMin, Vec3& outMax,
                            const std::string& onlyBody = {}) {
    if (!part || !part->model) return false;
    Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    bool any = false;
    const std::string lowBody = toLowerStr(onlyBody);
    for (const GmfObject& o : part->model->objects) {
        if ((o.type != 2 && o.type != 24) || o.mesh.verts.empty()) continue;
        if (isHelperMeshName(o.name)) continue;
        if (!lowBody.empty() && toLowerStr(o.name).find(lowBody) == std::string::npos) continue;
        const Mat4 ow = part->objectWorld(o);
        for (const Vec3& v : o.mesh.verts) {
            const Vec3 wp = transformPtLocal(ow, v);
            lo.x = std::min(lo.x, wp.x); lo.y = std::min(lo.y, wp.y); lo.z = std::min(lo.z, wp.z);
            hi.x = std::max(hi.x, wp.x); hi.y = std::max(hi.y, wp.y); hi.z = std::max(hi.z, wp.z);
            any = true;
        }
    }
    if (!any && !lowBody.empty()) {
        return computePartWorldBounds(part, outMin, outMax);
    }
    if (!any) return false;
    outMin = lo;
    outMax = hi;
    return true;
}

}  // namespace

bool botHasControlBoard(const Bot& bot) {
    for (const BotComponent& c : bot.components) {
        if (c.type == "ControlBoard") return true;
    }
    return false;
}

bool isWireableComponentType(const std::string& compType) {
    return compType == "SpinMotor" || compType == "ServoMotor" ||
           compType == "BurstMotor" || compType == "BurstPiston" ||
           compType == "ServoPiston" || compType == "Steering" ||
           compType == "Cannon" || compType == "Flamethrower" ||
           compType == "Hovercraft" || compType == "Magnet";
}

std::string defaultControlName(int ctrlType) {
    if (ctrlType == kCtrlSwitch) return "New Switch";
    if (ctrlType == kCtrlButton) return "New Button";
    return "New Analog";
}

std::vector<std::string> validActionsFor(const std::string& compType, int ctrlType) {
    if (compType == "SpinMotor" || compType == "ServoMotor") {
        if (ctrlType == kCtrlAnalog) return {"Spin Clockwise", "Spin Counter-clockwise"};
        if (ctrlType == kCtrlSwitch) return {"On/Off Clockwise", "On/Off Counter-clockwise"};
        if (ctrlType == kCtrlButton) return {"On Clockwise", "On Counter-clockwise"};
        return {};
    }
    if (compType == "BurstMotor" || compType == "BurstPiston") {
        return {"Fire"};
    }
    if (compType == "ServoPiston") {
        return {"Extend", "Retract"};
    }
    if (compType == "Steering") {
        return {"Forward", "Backward", "Left", "Right"};
    }
    if (compType == "Cannon") {
        return (ctrlType == kCtrlButton) ? std::vector<std::string>{"Fire"} : std::vector<std::string>{};
    }
    if (compType == "Flamethrower") {
        return (ctrlType == kCtrlButton || ctrlType == kCtrlAnalog) ? std::vector<std::string>{"Fire burst"} : std::vector<std::string>{};
    }
    if (compType == "Hovercraft") {
        return (ctrlType == kCtrlAnalog) ? std::vector<std::string>{"Forward", "Backward", "Left", "Right"} : std::vector<std::string>{};
    }
    if (compType == "Magnet") {
        if (ctrlType == kCtrlAnalog) return {"Attract", "Repel"};
        if (ctrlType == kCtrlSwitch) return {"Attract On/Off", "Repel On/Off"};
        if (ctrlType == kCtrlButton) return {"Attract On", "Repel On"};
        return {};
    }
    return {};
}

int findControlAtCell(const Bot& bot, int col, int row) {
    for (size_t i = 0; i < bot.controls.size(); ++i) {
        if (bot.controls[i].kind[0] == col && bot.controls[i].kind[1] == row) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int addControl(Bot& bot, int col, int row, int ctrlType, const std::string& name,
               const std::vector<int>& keys) {
    if (!isValidCell(col, row) || !isValidCtrlType(ctrlType)) return -1;
    if (findControlAtCell(bot, col, row) >= 0) return -1;
    BotControl c;
    c.name = sanitizeName(name, ctrlType);
    c.kind[0] = col;
    c.kind[1] = row;
    c.kind[2] = ctrlType;
    c.keys = normalizeKeys(ctrlType, keys);
    bot.controls.push_back(std::move(c));
    return static_cast<int>(bot.controls.size()) - 1;
}

bool updateControl(Bot& bot, int ctrlIdx, const std::string& name,
                   const std::vector<int>& keys) {
    if (ctrlIdx < 0 || ctrlIdx >= static_cast<int>(bot.controls.size())) return false;
    BotControl& c = bot.controls[static_cast<size_t>(ctrlIdx)];
    c.name = sanitizeName(name, c.kind[2]);
    c.keys = normalizeKeys(c.kind[2], keys);
    return true;
}

bool moveControlToCell(Bot& bot, int ctrlIdx, int newCol, int newRow) {
    if (ctrlIdx < 0 || ctrlIdx >= static_cast<int>(bot.controls.size())) return false;
    if (!isValidCell(newCol, newRow)) return false;
    const int existing = findControlAtCell(bot, newCol, newRow);
    if (existing >= 0 && existing != ctrlIdx) return false;
    BotControl& c = bot.controls[static_cast<size_t>(ctrlIdx)];
    const int oldCol = c.kind[0];
    const int oldRow = c.kind[1];
    if (oldCol == newCol && oldRow == newRow) return true;
    c.kind[0] = newCol;
    c.kind[1] = newRow;
    for (BotLink& l : bot.links) {
        if (l.control == oldCol && l.axis == oldRow) {
            l.control = newCol;
            l.axis = newRow;
        }
    }
    return true;
}

int removeControl(Bot& bot, int ctrlIdx) {
    if (ctrlIdx < 0 || ctrlIdx >= static_cast<int>(bot.controls.size())) return 0;
    const int col = bot.controls[static_cast<size_t>(ctrlIdx)].kind[0];
    const int row = bot.controls[static_cast<size_t>(ctrlIdx)].kind[1];
    bot.controls.erase(bot.controls.begin() + ctrlIdx);
    const size_t before = bot.links.size();
    bot.links.erase(std::remove_if(bot.links.begin(), bot.links.end(),
                                   [col, row](const BotLink& l) {
                                       return l.control == col && l.axis == row;
                                   }),
                    bot.links.end());
    return static_cast<int>(before - bot.links.size());
}

std::string getLinkAction(const Bot& bot, int compIdx, int col, int row, int subChannel) {
    for (const BotLink& l : bot.links) {
        if (l.component == compIdx && l.control == col && l.axis == row && l.invert == subChannel) {
            return l.function;
        }
    }
    return {};
}

void setComponentControlLinks(Bot& bot, int compIdx, int col, int row,
                              const std::string& posAction,
                              const std::string& negAction) {
    bot.links.erase(std::remove_if(bot.links.begin(), bot.links.end(),
                                   [compIdx, col, row](const BotLink& l) {
                                       return l.component == compIdx &&
                                              l.control == col &&
                                              l.axis == row;
                                   }),
                    bot.links.end());
    if (!posAction.empty()) {
        bot.links.push_back(BotLink{compIdx, posAction, col, row, 0});
    }
    if (!negAction.empty()) {
        bot.links.push_back(BotLink{compIdx, negAction, col, row, 1});
    }
}

std::vector<int> wiredComponentsForControl(const Bot& bot, int col, int row) {
    std::set<int> ids;
    for (const BotLink& l : bot.links) {
        if (l.control == col && l.axis == row && l.component >= 1) {
            ids.insert(l.component);
        }
    }
    return std::vector<int>(ids.begin(), ids.end());
}

int controlSignalKey(int col, int row) {
    return (col << 4) | (row & 0xF);
}

float evaluateAxisDrive(const Bot& bot, int compIdx, const std::map<int, float>& signals,
                        const std::string& posToken, const std::string& negToken) {
    float total = 0.f;
    for (const BotLink& l : bot.links) {
        if (l.component != compIdx || l.control < 0) continue;
        const auto it = signals.find(controlSignalKey(l.control, l.axis));
        if (it == signals.end()) continue;
        const float halfMag = std::max(0.f, it->second * (l.invert ? -1.f : 1.f));
        if (halfMag <= 0.f) continue;
        if (!negToken.empty() && l.function.find(negToken) != std::string::npos) {
            total -= halfMag;
        } else if (!posToken.empty() && l.function.find(posToken) != std::string::npos) {
            total += halfMag;
        }
    }
    return std::clamp(total, -1.f, 1.f);
}

bool evaluateFireSignal(const Bot& bot, int compIdx, const std::map<int, float>& signals) {
    for (const BotLink& l : bot.links) {
        if (l.component != compIdx || l.control < 0) continue;
        if (l.function.find("Fire") == std::string::npos) continue;
        const auto it = signals.find(controlSignalKey(l.control, l.axis));
        if (it == signals.end()) continue;
        if (std::fabs(it->second) > 0.5f) return true;
    }
    return false;
}

void WiringPreviewPose::reset(size_t numComps) {
    angle.assign(numComps, 0.f);
    angVel.assign(numComps, 0.f);
    slidePos.assign(numComps, 0.f);
    slideVel.assign(numComps, 0.f);
    steerAngle.assign(numComps, 0.f);
    rollAngle.assign(numComps, 0.f);
    rollVel.assign(numComps, 0.f);
    burstState.assign(numComps, PreviewBurstState::Idle);
    burstTimer.assign(numComps, 0.f);
    burstCooldown.assign(numComps, 0.f);
    justFired.assign(numComps, false);
    commandedThrottle.assign(numComps, 0.f);
    inertia.assign(numComps, 0.25f);
    movingMass.assign(numComps, 1.f);
    isWheelDrive.assign(numComps, false);
    hingeLimited.assign(numComps, false);
    hingeLocked.assign(numComps, false);
    hingeMinLimit.assign(numComps, -3.1415927f);
    hingeMaxLimit.assign(numComps, 3.1415927f);
    prepared = false;
}

void WiringPreviewPose::repreparePreservingPose(const Bot& bot, const AssembledBot& assembled,
                                                const ComponentCatalog& catalog) {
    if (!prepared || angle.empty()) {
        prepare(bot, assembled, catalog);
        return;
    }
    const auto oldAngle = angle;
    const auto oldAngVel = angVel;
    const auto oldSlidePos = slidePos;
    const auto oldSlideVel = slideVel;
    const auto oldSteerAngle = steerAngle;
    const auto oldRollAngle = rollAngle;
    const auto oldRollVel = rollVel;
    const auto oldBurstState = burstState;
    const auto oldBurstTimer = burstTimer;
    const auto oldBurstCooldown = burstCooldown;

    prepare(bot, assembled, catalog);

    const size_t n = std::min(oldAngle.size(), angle.size());
    for (size_t i = 0; i < n; ++i) {
        angle[i] = oldAngle[i];
        angVel[i] = oldAngVel[i];
        slidePos[i] = oldSlidePos[i];
        slideVel[i] = oldSlideVel[i];
        steerAngle[i] = oldSteerAngle[i];
        rollAngle[i] = oldRollAngle[i];
        rollVel[i] = oldRollVel[i];
        burstState[i] = oldBurstState[i];
        burstTimer[i] = oldBurstTimer[i];
        burstCooldown[i] = oldBurstCooldown[i];
    }
}

void WiringPreviewPose::prepare(const Bot& bot, const AssembledBot& assembled,
                                const ComponentCatalog& catalog) {
    const size_t n = bot.components.size();
    reset(n);
    if (n <= 1) {
        prepared = true;
        return;
    }

    std::vector<const PlacedPart*> partByComp(n, nullptr);
    for (const PlacedPart& pp : assembled.parts) {
        if (pp.componentIndex >= 0 && pp.componentIndex < static_cast<int>(n)) {
            partByComp[static_cast<size_t>(pp.componentIndex)] = &pp;
        }
    }

    std::vector<std::vector<size_t>> children(n);
    for (size_t i = 1; i < n; ++i) {
        const int p = bot.components[i].parent;
        if (p > 0 && p < static_cast<int>(n)) {
            children[static_cast<size_t>(p)].push_back(i);
        }
    }

    auto addBoxInertia = [](float& accI, float mass, Vec3 lo, Vec3 hi, Vec3 axisPt, Vec3 axisDir) {
        const float dx = hi.x - lo.x;
        const float dy = hi.y - lo.y;
        const float dz = hi.z - lo.z;
        const float iSelf = mass * (dx * dx + dy * dy + dz * dz) / 12.f;
        const Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
        const Vec3 v{ctr.x - axisPt.x, ctr.y - axisPt.y, ctr.z - axisPt.z};
        const float proj = dot3(v, axisDir);
        const float r2 = std::max(0.f, dot3(v, v) - proj * proj);
        accI += iSelf + mass * r2;
    };

    for (size_t i = 1; i < n; ++i) {
        const BotComponent& c = bot.components[i];
        const PlacedPart* pPart = partByComp[i];
        const ComponentStats* st = catalog.statsFor(c.file);

        bool isSteer = (c.type == "Steering");
        if (isSteer) isWheelDrive[i] = true;

        Vec3 axisPt{0.f, 0.f, 0.f};
        Vec3 axisDir{0.f, 1.f, 0.f};
        bool hasHinge = false;
        std::string movingBody;
        if (pPart && pPart->model && !pPart->model->hinges.empty()) {
            const GmfHinge& hg = pPart->model->hinges[0];
            hasHinge = true;
            const std::string masterBody = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(c.file);
            const bool flipMoving = isHingedComponentMountedOnB2(*pPart->model, masterBody, hg);
            movingBody = flipMoving ? hg.b1 : hg.b2;
            axisPt = transformPtLocal(pPart->world, hg.point);
            Vec3 localAx = (c.type == "BurstMotor")
                ? (flipMoving ? Vec3{-hg.axis.x, -hg.axis.y, -hg.axis.z} : hg.axis)
                : pPart->model->canonicalMotorAxis(hg, flipMoving, pPart->world);
            axisDir = normalizeLocal(transformDirLocal(pPart->world, localAx));
            if (c.type == "SpinMotor" || c.type == "ServoMotor") {
                const bool locked = hg.isLimited && std::fabs(hg.maxLimit - hg.minLimit) < 0.02f;
                hingeLimited[i] = hg.isLimited;
                hingeLocked[i] = locked;
                if (locked) {
                    hingeMinLimit[i] = 0.f;
                    hingeMaxLimit[i] = 0.f;
                } else if (hg.isLimited) {
                    const bool axisFlipped = dot3(localAx, hg.axis) < 0.f;
                    const float loRaw = axisFlipped ? -hg.maxLimit : hg.minLimit;
                    const float hiRaw = axisFlipped ? -hg.minLimit : hg.maxLimit;
                    hingeMinLimit[i] = std::min(std::min(loRaw, hiRaw), 0.f);
                    hingeMaxLimit[i] = std::max(std::max(loRaw, hiRaw), 0.f);
                }
            }
        } else if (isSteer && pPart && pPart->model && !pPart->model->carWheels.empty()) {
            const GmfCarWheel& cw = pPart->model->carWheels[0];
            axisPt = transformPtLocal(pPart->world, cw.point);
            axisDir = normalizeLocal(transformDirLocal(pPart->world, cw.axis));
        } else if (st && !st->prismaticBody.empty()) {
            movingBody = st->prismaticBody;
        }

        // Gather direct moving children + all their descendants.
        std::vector<size_t> subtree;
        std::queue<size_t> q;
        std::vector<uint8_t> seen(n, 0);
        for (size_t ch : children[i]) {
            const BotComponent& cc = bot.components[ch];
            const bool attached = isSteer || isChildAttachedToMovingBody(bot, pPart, st, cc);
            if (!attached) continue;
            if (cc.type == "Wheel") isWheelDrive[i] = true;
            if (!seen[ch]) {
                seen[ch] = 1;
                subtree.push_back(ch);
                q.push(ch);
            }
        }
        while (!q.empty()) {
            const size_t cur = q.front();
            q.pop();
            for (size_t ch : children[cur]) {
                if (!seen[ch]) {
                    seen[ch] = 1;
                    subtree.push_back(ch);
                    q.push(ch);
                }
            }
        }

        float accI = 0.f;
        float accM = 0.f;
        if (pPart && pPart->model && (hasHinge || !movingBody.empty())) {
            const float selfM = estimateMovingBodyMass(pPart->model.get(), movingBody);
            accM += selfM;
            Vec3 lo, hi;
            if (computePartWorldBounds(pPart, lo, hi, movingBody)) {
                addBoxInertia(accI, selfM, lo, hi, axisPt, axisDir);
            }
        }
        for (size_t si : subtree) {
            const BotComponent& sc = bot.components[si];
            const PlacedPart* sPart = partByComp[si];
            const ComponentStats* sst = catalog.statsFor(sc.file);
            const float m = estimateCompMass(sPart ? sPart->model.get() : nullptr, sst);
            accM += m;
            Vec3 lo, hi;
            if (computePartWorldBounds(sPart, lo, hi)) {
                addBoxInertia(accI, m, lo, hi, axisPt, axisDir);
            }
        }
        inertia[i] = std::max(0.08f, accI);
        movingMass[i] = std::max(1.0f, accM);
    }

    prepared = true;
}

void WiringPreviewPose::step(const Bot& bot, const AssembledBot& assembled,
                             const ComponentCatalog& catalog,
                             const std::map<int, float>& signals, float dt) {
    const size_t n = bot.components.size();
    if (!prepared || angle.size() != n) {
        prepare(bot, assembled, catalog);
    }
    justFired.assign(n, false);
    commandedThrottle.assign(n, 0.f);

    const float clampedDt = std::clamp(dt, 0.f, 0.05f);
    if (clampedDt <= 0.f) return;

    const int substeps = std::max(1, static_cast<int>(std::ceil(clampedDt * 60.f)));
    const float h = clampedDt / static_cast<float>(substeps);

    for (int stepIdx = 0; stepIdx < substeps; ++stepIdx) {
        for (size_t i = 1; i < n; ++i) {
            const BotComponent& c = bot.components[i];
            const ComponentStats* st = catalog.statsFor(c.file);
            const int ci = static_cast<int>(i);
            const float invI = 1.f / std::max(0.08f, inertia[i]);
            const float invM = 1.f / std::max(1.0f, movingMass[i]);

            if (c.type == "SpinMotor") {
                if (hingeLocked[i]) {
                    angle[i] = 0.f;
                    angVel[i] = 0.f;
                    commandedThrottle[i] = 0.f;
                    continue;
                }
                const float t = evaluateAxisDrive(bot, ci, signals, "Clockwise", "Counter-clockwise");
                commandedThrottle[i] = std::fabs(t);
                float ratedSpeed = (st && st->speed > 0.f) ? st->speed : 24.f;
                const float gain = (st && st->gain > 0.f) ? st->gain : 14.f;
                if (isWheelDrive[i]) {
                    // Match PhysicsWorld::setWheelDrive for an unloaded/airborne wheel (15 N*m drive, free coast).
                    if (std::fabs(t) > 0.01f) {
                        angVel[i] = slewToward(angVel[i], t * ratedSpeed, (15.f * invI) * h);
                    } else {
                        angVel[i] *= std::exp(-1.5f * h);
                    }
                } else if (hingeLimited[i]) {
                    ratedSpeed = std::min(ratedSpeed, 16.f);
                    const float power = std::min(gain * kTorqueScale * kMotorPowerFrac, 4000.f);
                    if (std::fabs(t) > 0.01f) {
                        angVel[i] = slewToward(angVel[i], t * ratedSpeed, (power * invI) * h);
                    } else {
                        angVel[i] *= std::exp(-3.0f * h);
                    }
                } else {
                    ratedSpeed = ra2::sim::ra2EffectiveSpinSpeed(ratedSpeed);
                    const float power = std::min(gain * kTorqueScale * kMotorPowerFrac, 100000.f);
                    const float tau = (std::fabs(t) > 0.01f) ? power : (power * 0.5f);
                    angVel[i] = slewToward(angVel[i], t * ratedSpeed, (tau * invI) * h);
                }
                angle[i] += angVel[i] * h;
                if (hingeLimited[i]) {
                    if (angle[i] > hingeMaxLimit[i]) {
                        angle[i] = hingeMaxLimit[i];
                        if (angVel[i] > 0.f) angVel[i] = 0.f;
                    } else if (angle[i] < hingeMinLimit[i]) {
                        angle[i] = hingeMinLimit[i];
                        if (angVel[i] < 0.f) angVel[i] = 0.f;
                    }
                }
            } else if (c.type == "ServoMotor") {
                const float t = evaluateAxisDrive(bot, ci, signals, "Clockwise", "Counter-clockwise");
                commandedThrottle[i] = std::fabs(t);
                const float ratedSpeed = (st && st->speed > 0.f) ? st->speed : 8.f;
                const float gain = (st && st->gain > 0.f) ? st->gain : 12.f;
                const float activeTorque = gain * kTorqueScale * 4.5f;
                const float holdTorque = gain * kTorqueScale * 8.0f;
                const float tau = (std::fabs(t) > 0.01f) ? activeTorque : holdTorque;
                angVel[i] = slewToward(angVel[i], t * ratedSpeed, (tau * invI) * h);
                angle[i] += angVel[i] * h;
            } else if (c.type == "BurstMotor") {
                const float target = c.hasBurstLimits ? c.burstEnd : 0.f;
                const float absTarget = std::fabs(target);
                const float dir = target >= 0.f ? 1.f : -1.f;
                const float rawFireSpeed = (st && st->burstSpeed > 0.f)
                    ? st->burstSpeed
                    : std::max(st ? st->speed : 0.f, 0.f);
                const float fireSpeed = rawFireSpeed > 0.f ? ra2::sim::ra2EffectiveSpinSpeed(rawFireSpeed) : 0.f;
                const float fireGain = (st && st->burstGain > 0.f)
                    ? st->burstGain
                    : std::max(st ? st->gain : 0.f, 0.f);
                constexpr float kBurstTorqueScale = 40.f;
                const float fireTorque = fireGain * kBurstTorqueScale;
                const float retractSpeed = (st && st->speed > 0.f)
                    ? (fireSpeed > 0.f ? std::min(st->speed, fireSpeed * 0.5f) : st->speed)
                    : (fireSpeed * 0.5f);
                const float rawRetractTorque = (st ? st->gain : 0.f) * kBurstTorqueScale;
                const float retractTorque = (st && st->gain > 0.f)
                    ? (fireTorque > 0.f ? std::min(rawRetractTorque, fireTorque) : rawRetractTorque)
                    : (fireTorque * 0.5f);
                constexpr float kHoldSecs = 0.50f;
                const bool fire = evaluateFireSignal(bot, ci, signals);

                if (fireTorque <= 0.f && retractTorque <= 0.f) {
                    burstState[i] = PreviewBurstState::Idle;
                    burstTimer[i] = 0.f;
                    continue;
                }

                if (burstState[i] == PreviewBurstState::Idle) {
                    if (fire && absTarget > 1e-3f) {
                        burstState[i] = PreviewBurstState::Firing;
                        burstTimer[i] = 0.f;
                        justFired[i] = true;
                    }
                } else if (burstState[i] == PreviewBurstState::Firing) {
                    burstTimer[i] += h;
                    angVel[i] = slewToward(angVel[i], dir * fireSpeed, (fireTorque * invI) * h);
                    angle[i] += angVel[i] * h;
                    const float rem = (target - angle[i]) * dir;
                    const float maxFireTime = std::max(0.35f, (absTarget / std::max(fireSpeed, 1.f)) * 3.f);
                    if (rem <= 0.01f || burstTimer[i] >= maxFireTime) {
                        angle[i] = target;
                        angVel[i] = 0.f;
                        burstState[i] = PreviewBurstState::Holding;
                        burstTimer[i] = 0.f;
                    }
                } else if (burstState[i] == PreviewBurstState::Holding) {
                    burstTimer[i] += h;
                    angle[i] = target;
                    angVel[i] = 0.f;
                    if (burstTimer[i] >= kHoldSecs) {
                        burstState[i] = PreviewBurstState::Retracting;
                        burstTimer[i] = 0.f;
                    }
                } else if (burstState[i] == PreviewBurstState::Retracting) {
                    burstTimer[i] += h;
                    angVel[i] = slewToward(angVel[i], -dir * retractSpeed, (retractTorque * invI) * h);
                    angle[i] += angVel[i] * h;
                    const float maxRetractTime = std::max(0.50f, (absTarget / std::max(retractSpeed, 0.5f)) * 3.f);
                    if ((angle[i] * dir <= 0.01f && burstTimer[i] >= 0.05f) || burstTimer[i] >= maxRetractTime) {
                        angle[i] = 0.f;
                        angVel[i] = 0.f;
                        burstState[i] = PreviewBurstState::Idle;
                        burstTimer[i] = 0.f;
                    }
                }
            } else if (c.type == "BurstPiston") {
                const float stroke = (st && st->hasPrismatic()) ? std::fabs(st->prismaticHi - st->prismaticLo) : 0.f;
                const float fireSpeed = std::max(st ? st->speed : 0.f, 10.f);
                const float fireForce = std::max(st ? st->gain : 0.f, 20.f) * kPistonForceScale;
                const float retractSpeed = std::clamp(fireSpeed * 0.05f, 2.0f, 3.0f);
                const float retractForce = fireForce * 0.5f;
                constexpr float kHoldSecs = 0.20f;
                constexpr float kCooldownSecs = 1.0f;
                burstCooldown[i] = std::max(0.f, burstCooldown[i] - h);
                const bool fire = evaluateFireSignal(bot, ci, signals);

                if (burstState[i] == PreviewBurstState::Idle) {
                    if (fire && burstCooldown[i] <= 0.f && stroke > 1e-3f) {
                        burstState[i] = PreviewBurstState::Firing;
                        burstTimer[i] = 0.f;
                        burstCooldown[i] = kCooldownSecs;
                        justFired[i] = true;
                    }
                } else if (burstState[i] == PreviewBurstState::Firing) {
                    burstTimer[i] += h;
                    slideVel[i] = slewToward(slideVel[i], fireSpeed, (fireForce * invM) * h);
                    slidePos[i] += slideVel[i] * h;
                    const float maxFireTime = std::max(0.25f, (stroke / std::max(fireSpeed, 0.5f)) * 3.f);
                    if (stroke - slidePos[i] <= 0.005f || burstTimer[i] >= maxFireTime) {
                        slidePos[i] = stroke;
                        slideVel[i] = 0.f;
                        burstState[i] = PreviewBurstState::Holding;
                        burstTimer[i] = 0.f;
                    }
                } else if (burstState[i] == PreviewBurstState::Holding) {
                    burstTimer[i] += h;
                    slidePos[i] = stroke;
                    slideVel[i] = 0.f;
                    if (burstTimer[i] >= kHoldSecs) {
                        burstState[i] = PreviewBurstState::Retracting;
                        burstTimer[i] = 0.f;
                    }
                } else if (burstState[i] == PreviewBurstState::Retracting) {
                    burstTimer[i] += h;
                    slideVel[i] = slewToward(slideVel[i], -retractSpeed, (retractForce * invM) * h);
                    slidePos[i] += slideVel[i] * h;
                    const float maxRetractTime = std::max(0.50f, (stroke / std::max(retractSpeed, 0.5f)) * 3.f);
                    if ((slidePos[i] <= 0.005f && burstTimer[i] >= 0.05f) || burstTimer[i] >= maxRetractTime) {
                        slidePos[i] = 0.f;
                        slideVel[i] = 0.f;
                        burstState[i] = PreviewBurstState::Idle;
                        burstTimer[i] = 0.f;
                    }
                }
            } else if (c.type == "ServoPiston") {
                const float stroke = (st && st->hasPrismatic()) ? std::fabs(st->prismaticHi - st->prismaticLo) : 0.f;
                const float e = evaluateAxisDrive(bot, ci, signals, "Extend", "Retract");
                commandedThrottle[i] = std::fabs(e);
                const float ratedSpeed = (st && st->speed > 0.f) ? st->speed : 2.f;
                const float gain = (st && st->gain > 0.f) ? st->gain : 20.f;
                const float force = (std::fabs(e) > 0.01f)
                    ? (gain * kPistonForceScale * 4.0f)
                    : (gain * kPistonForceScale * 6.0f);
                slideVel[i] = slewToward(slideVel[i], e * ratedSpeed, (force * invM) * h);
                slidePos[i] += slideVel[i] * h;
                if (slidePos[i] <= 0.f) {
                    slidePos[i] = 0.f;
                    if (slideVel[i] < 0.f) slideVel[i] = 0.f;
                } else if (slidePos[i] >= stroke) {
                    slidePos[i] = stroke;
                    if (slideVel[i] > 0.f) slideVel[i] = 0.f;
                }
            } else if (c.type == "Steering") {
                const float thr = evaluateAxisDrive(bot, ci, signals, "Forward", "Backward");
                const float stv = evaluateAxisDrive(bot, ci, signals, "Left", "Right");
                commandedThrottle[i] = std::fabs(thr);
                constexpr float kRatedSpeed = 28.f;
                steerAngle[i] = slewToward(steerAngle[i], -stv * 0.61f, 6.0f * h);
                if (std::fabs(thr) > 0.01f) {
                    rollVel[i] = slewToward(rollVel[i], thr * kRatedSpeed, (15.f * invI) * h);
                } else {
                    rollVel[i] *= std::exp(-1.5f * h);
                }
                rollAngle[i] += rollVel[i] * h;
            }
        }
    }
}

void WiringPreviewPose::computePartDeltas(const Bot& bot, const AssembledBot& assembled,
                                          const ComponentCatalog& catalog,
                                          std::vector<Mat4>& outBodyDelta,
                                          std::vector<Mat4>& outMovingDelta,
                                          std::vector<std::vector<Mat4>>& outSteerHubDelta) const {
    const size_t n = bot.components.size();
    outBodyDelta.assign(n, Mat4{});
    outMovingDelta.assign(n, Mat4{});
    outSteerHubDelta.assign(n, {});
    if (n == 0) return;

    std::vector<const PlacedPart*> partByComp(n, nullptr);
    for (const PlacedPart& pp : assembled.parts) {
        if (pp.componentIndex >= 0 && pp.componentIndex < static_cast<int>(n)) {
            partByComp[static_cast<size_t>(pp.componentIndex)] = &pp;
        }
    }

    std::vector<Mat4> localMove(n, Mat4{});
    std::vector<std::vector<Mat4>> localHub(n);
    for (size_t i = 1; i < n; ++i) {
        const BotComponent& c = bot.components[i];
        const PlacedPart* part = partByComp[i];
        if (!part || !part->model) continue;
        const ComponentStats* st = catalog.statsFor(c.file);

        if ((c.type == "SpinMotor" || c.type == "ServoMotor") && !part->model->hinges.empty()) {
            const float a = (i < angle.size()) ? angle[i] : 0.f;
            if (std::fabs(a) > 1e-6f) {
                const GmfHinge& hg = part->model->hinges[0];
                const Vec3 pt = transformPtLocal(part->world, hg.point);
                const std::string masterBody = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(c.file);
                const bool flipMoving = isHingedComponentMountedOnB2(*part->model, masterBody, hg);
                const Vec3 localAx = part->model->canonicalMotorAxis(hg, flipMoving, part->world);
                const Vec3 ax = normalizeLocal(transformDirLocal(part->world, localAx));
                localMove[i] = translation({-pt.x, -pt.y, -pt.z}) *
                               rotationAxisAngle(ax, a) *
                               translation(pt);
            }
        } else if (c.type == "BurstMotor" && !part->model->hinges.empty()) {
            const float a = (i < angle.size()) ? angle[i] : 0.f;
            if (std::fabs(a) > 1e-6f) {
                const GmfHinge& hg = part->model->hinges[0];
                const Vec3 pt = transformPtLocal(part->world, hg.point);
                Vec3 localAx = hg.axis;
                const std::string masterBody = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(c.file);
                if (isHingedComponentMountedOnB2(*part->model, masterBody, hg)) {
                    localAx = {-localAx.x, -localAx.y, -localAx.z};
                }
                const Vec3 ax = normalizeLocal(transformDirLocal(part->world, localAx));
                localMove[i] = translation({-pt.x, -pt.y, -pt.z}) *
                               rotationAxisAngle(ax, a) *
                               translation(pt);
            }
        } else if ((c.type == "BurstPiston" || c.type == "ServoPiston") && st && st->hasPrismatic()) {
            const float s = (i < slidePos.size()) ? slidePos[i] : 0.f;
            if (std::fabs(s) > 1e-6f) {
                const float extSign = (st->prismaticHi < st->prismaticLo) ? -1.f : 1.f;
                const Vec3 ax = normalizeLocal(transformDirLocal(
                    part->world,
                    {st->prismaticAxis[0] * extSign,
                     st->prismaticAxis[1] * extSign,
                     st->prismaticAxis[2] * extSign}));
                localMove[i] = translation({ax.x * s, ax.y * s, ax.z * s});
            }
        } else if (c.type == "Steering" && !part->model->carWheels.empty()) {
            const float sa = (i < steerAngle.size()) ? steerAngle[i] : 0.f;
            const float ra = (i < rollAngle.size()) ? rollAngle[i] : 0.f;
            localHub[i].resize(part->model->carWheels.size());
            outSteerHubDelta[i].resize(part->model->carWheels.size());
            for (size_t k = 0; k < part->model->carWheels.size(); ++k) {
                const GmfCarWheel& cw = part->model->carWheels[k];
                const Vec3 pt = transformPtLocal(part->world, cw.point);
                const Vec3 rollAx = normalizeLocal(transformDirLocal(part->world, cw.axis));
                const Vec3 steerAx = normalizeLocal(transformDirLocal(part->world, cw.susp));
                localHub[i][k] = translation({-pt.x, -pt.y, -pt.z}) *
                                 rotationAxisAngle(rollAx, ra) *
                                 rotationAxisAngle(steerAx, sa) *
                                 translation(pt);
            }
        }
    }

    std::vector<uint8_t> resolved(n, 0);
    resolved[0] = 1;
    std::function<void(size_t)> resolve = [&](size_t i) {
        if (resolved[i] == 2) return;
        if (resolved[i] == 1) {
            resolved[i] = 2;
            return;
        }
        resolved[i] = 1;

        const BotComponent& c = bot.components[i];
        const int p = c.parent;
        if (p > 0 && p < static_cast<int>(n)) {
            const size_t pi = static_cast<size_t>(p);
            resolve(pi);
            const BotComponent& pc = bot.components[pi];
            const PlacedPart* pPart = partByComp[pi];
            const GmfObject* parentAp = (pPart && pPart->model) ? pPart->model->attachPoint(c.parentMount) : nullptr;
            bool attachedHub = false;
            if (pc.type == "Steering" && pPart && pPart->model && parentAp && !localHub[pi].empty()) {
                for (size_t k = 0; k < pPart->model->carWheels.size() && k < localHub[pi].size(); ++k) {
                    if (ieqStr(parentAp->attachHost, pPart->model->carWheels[k].b2)) {
                        outBodyDelta[i] = localHub[pi][k] * outBodyDelta[pi];
                        attachedHub = true;
                        break;
                    }
                }
            }
            if (!attachedHub) {
                const ComponentStats* pst = catalog.statsFor(pc.file);
                const bool onMoving = isChildAttachedToMovingBody(bot, pPart, pst, c);
                outBodyDelta[i] = onMoving ? outMovingDelta[pi] : outBodyDelta[pi];
            }
        } else {
            outBodyDelta[i] = Mat4{};
        }

        outMovingDelta[i] = localMove[i] * outBodyDelta[i];
        for (size_t k = 0; k < localHub[i].size(); ++k) {
            outSteerHubDelta[i][k] = localHub[i][k] * outBodyDelta[i];
        }
        resolved[i] = 2;
    };

    for (size_t i = 1; i < n; ++i) {
        resolve(i);
    }
}

AssembledBot buildLivePreviewAssembled(const Bot& bot,
                                       const AssembledBot& assembled,
                                       const ComponentCatalog& catalog,
                                       const std::vector<Mat4>& bodyDelta,
                                       const std::vector<Mat4>& movingDelta,
                                       const std::vector<std::vector<Mat4>>& steerHubDelta) {
    (void)steerHubDelta;
    bool anyMoved = false;
    for (size_t i = 1; i < bodyDelta.size(); ++i) {
        if (!isMatIdentityLocal(bodyDelta[i])) { anyMoved = true; break; }
    }
    if (!anyMoved) {
        for (size_t i = 1; i < movingDelta.size(); ++i) {
            if (!isMatIdentityLocal(movingDelta[i])) { anyMoved = true; break; }
        }
    }
    if (!anyMoved) return assembled;

    AssembledBot live = assembled;
    for (PlacedPart& pp : live.parts) {
        const int ci = pp.componentIndex;
        if (ci < 1 || ci >= static_cast<int>(bot.components.size())) continue;
        const size_t sci = static_cast<size_t>(ci);
        const Mat4 origWorld = pp.world;
        const Mat4 bDelta = (sci < bodyDelta.size()) ? bodyDelta[sci] : Mat4{};
        const Mat4 mDelta = (sci < movingDelta.size()) ? movingDelta[sci] : bDelta;
        pp.world = origWorld * bDelta;

        if (!matsCloseLocal(bDelta, mDelta)) {
            const BotComponent& c = bot.components[sci];
            const ComponentStats* st = catalog.statsFor(c.file);
            std::string movingHost = pp.hingeHost;
            if (movingHost.empty() && pp.model && !pp.model->hinges.empty() &&
                (c.type == "SpinMotor" || c.type == "ServoMotor" || c.type == "BurstMotor")) {
                const std::string masterBody = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(c.file);
                const GmfHinge& hg = pp.model->hinges[0];
                movingHost = isHingedComponentMountedOnB2(*pp.model, masterBody, hg) ? hg.b1 : hg.b2;
            } else if (movingHost.empty() && (c.type == "BurstPiston" || c.type == "ServoPiston") && st && st->hasPrismatic()) {
                movingHost = st->prismaticBody;
            }
            if (!movingHost.empty()) {
                pp.hingeHost = movingHost;
                pp.hingeDelta = pp.hingeDelta * origWorld * mDelta * inverseRigidLocal(pp.world);
            }
        }
    }
    return live;
}

AutoWireResult autoWireBot(Bot& bot,
                           const AssembledBot& assembled,
                           const ComponentCatalog& catalog) {
    AutoWireResult result;
    bot.controls.clear();
    bot.links.clear();
    const size_t n = bot.components.size();
    if (!botHasControlBoard(bot) || n <= 1) return result;

    std::vector<const PlacedPart*> partByComp(n, nullptr);
    for (const PlacedPart& pp : assembled.parts) {
        if (pp.componentIndex >= 0 && pp.componentIndex < static_cast<int>(n)) {
            partByComp[static_cast<size_t>(pp.componentIndex)] = &pp;
        }
    }

    std::vector<std::vector<size_t>> children(n);
    for (size_t i = 1; i < n; ++i) {
        const int p = bot.components[i].parent;
        if (p > 0 && p < static_cast<int>(n)) {
            children[static_cast<size_t>(p)].push_back(i);
        }
    }

    auto hasWheelOnMovingSubtree = [&](size_t compIdx) -> bool {
        const PlacedPart* pPart = partByComp[compIdx];
        const ComponentStats* st = catalog.statsFor(bot.components[compIdx].file);
        std::queue<size_t> q;
        std::vector<uint8_t> seen(n, 0);
        for (size_t ch : children[compIdx]) {
            if (!isChildAttachedToMovingBody(bot, pPart, st, bot.components[ch])) continue;
            if (!seen[ch]) { seen[ch] = 1; q.push(ch); }
        }
        while (!q.empty()) {
            const size_t cur = q.front();
            q.pop();
            if (bot.components[cur].type == "Wheel") return true;
            for (size_t ch : children[cur]) {
                if (!seen[ch]) { seen[ch] = 1; q.push(ch); }
            }
        }
        return false;
    };

    struct DriveSpinInfo {
        int compIdx = -1;
        Vec3 pJolt{};
        Vec3 thrustCw{};
        float fwdCw = 0.f;
        float tauYCw = 0.f;
    };

    std::vector<DriveSpinInfo> driveSpinMotors;
    std::vector<int> steeringComps;
    std::vector<int> hovercraftComps;
    std::vector<int> weaponSpinMotors;
    std::vector<int> burstMotors;
    std::vector<int> burstPistons;
    std::vector<int> servoMotors;
    std::vector<int> servoPistons;
    std::vector<int> cannons;
    std::vector<int> flamethrowers;
    std::vector<int> magnets;

    const Mat4 noseTm = rotationAxisAngle({0.f, 1.f, 0.f}, -bot.orientation);

    for (size_t i = 1; i < n; ++i) {
        const BotComponent& c = bot.components[i];
        const int ci = static_cast<int>(i);
        if (c.type == "SpinMotor") {
            if (hasWheelOnMovingSubtree(i)) {
                DriveSpinInfo info;
                info.compIdx = ci;
                const PlacedPart* pPart = partByComp[i];
                if (pPart && pPart->model && !pPart->model->hinges.empty()) {
                    const GmfHinge& hg = pPart->model->hinges[0];
                    const ComponentStats* st = catalog.statsFor(c.file);
                    const std::string masterBody = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(c.file);
                    const bool flipMoving = isHingedComponentMountedOnB2(*pPart->model, masterBody, hg);
                    Vec3 localAx = pPart->model->canonicalMotorAxis(hg, flipMoving, pPart->world);
                    for (const GmfObject& o : pPart->model->objects) {
                        if (o.type != 21 || o.attachKind.empty()) continue;
                        if (toLowerStr(o.attachKind).find("axle_m") != std::string::npos) {
                            Vec3 axleMLocal = hg.axis;
                            const float dot = hg.axis.x * o.tm.m[2][0] + hg.axis.y * o.tm.m[2][1] + hg.axis.z * o.tm.m[2][2];
                            if (dot < -1e-4f) axleMLocal = {-hg.axis.x, -hg.axis.y, -hg.axis.z};
                            if (flipMoving) axleMLocal = {-axleMLocal.x, -axleMLocal.y, -axleMLocal.z};
                            if (dot3(localAx, axleMLocal) < 0.f) localAx = {-localAx.x, -localAx.y, -localAx.z};
                            break;
                        }
                    }
                    float wheelAxisSign = 1.f;
                    for (size_t ch : children[i]) {
                        if (bot.components[ch].type != "Wheel") continue;
                        if (!isChildAttachedToMovingBody(bot, pPart, st, bot.components[ch])) continue;
                        const PlacedPart* wPart = partByComp[ch];
                        if (!wPart || !wPart->model) continue;
                        if (const GmfObject* wMount = wPart->model->attachPoint(bot.components[ch].mount)) {
                            if (wMount->tm.m[2][2] < -0.5f) {
                                wheelAxisSign = -1.f;
                                break;
                            }
                        }
                    }
                    const Vec3 pModel = transformPtLocal(pPart->world, hg.point);
                    const Vec3 dModel = normalizeLocal(transformDirLocal(pPart->world, localAx));
                    const Vec3 pRot = transformPtLocal(noseTm, pModel);
                    const Vec3 dRot = normalizeLocal(transformDirLocal(noseTm, dModel));
                    info.pJolt = {pRot.x, pRot.y, -pRot.z};
                    const Vec3 dJolt{dRot.x * wheelAxisSign, dRot.y * wheelAxisSign, -dRot.z * wheelAxisSign};
                    // Matches simtest/main.cpp: motorSign = -1, rx = -a.axis.z, rz = a.axis.x -> thrustCw = (dJolt.z, 0, -dJolt.x).
                    info.thrustCw = {dJolt.z, 0.f, -dJolt.x};
                    // Forward in Jolt space is F_jolt = (0, 0, -1).
                    info.fwdCw = -info.thrustCw.z;
                }
                driveSpinMotors.push_back(info);
            } else {
                weaponSpinMotors.push_back(ci);
            }
        } else if (c.type == "Steering") {
            steeringComps.push_back(ci);
        } else if (c.type == "Hovercraft") {
            hovercraftComps.push_back(ci);
        } else if (c.type == "BurstMotor") {
            burstMotors.push_back(ci);
        } else if (c.type == "BurstPiston") {
            burstPistons.push_back(ci);
        } else if (c.type == "ServoMotor") {
            servoMotors.push_back(ci);
        } else if (c.type == "ServoPiston") {
            servoPistons.push_back(ci);
        } else if (c.type == "Cannon") {
            cannons.push_back(ci);
        } else if (c.type == "Flamethrower") {
            flamethrowers.push_back(ci);
        } else if (c.type == "Magnet") {
            magnets.push_back(ci);
        }
    }

    result.driveComponents = static_cast<int>(driveSpinMotors.size() + steeringComps.size() + hovercraftComps.size());
    result.weaponComponents = static_cast<int>(
        weaponSpinMotors.size() + burstMotors.size() + burstPistons.size() +
        servoMotors.size() + servoPistons.size() + cannons.size() +
        flamethrowers.size() + magnets.size());

    if (result.driveComponents == 0 && result.weaponComponents == 0) return result;

    // Centroid of drive wheels in Jolt space (chassis origin fallback for single off-center motor).
    float cx = 0.f, cz = 0.f;
    if (driveSpinMotors.size() > 1) {
        for (const DriveSpinInfo& d : driveSpinMotors) {
            cx += d.pJolt.x;
            cz += d.pJolt.z;
        }
        const float inv = 1.f / static_cast<float>(driveSpinMotors.size());
        cx *= inv;
        cz *= inv;
    }
    for (DriveSpinInfo& d : driveSpinMotors) {
        d.tauYCw = (d.pJolt.z - cz) * d.thrustCw.x - (d.pJolt.x - cx) * d.thrustCw.z;
    }

    // Cell allocation across the 3x3 transmitter grid: (0,0), (1,0), (2,0), (0,1), ...
    auto nextFreeCell = [&](int& outCol, int& outRow) -> bool {
        for (int r = 0; r < kGridRows; ++r) {
            for (int c = 0; c < kGridCols; ++c) {
                if (findControlAtCell(bot, c, r) < 0) {
                    outCol = c;
                    outRow = r;
                    return true;
                }
            }
        }
        return false;
    };

    std::set<int> usedKeys;
    auto pickSingleKey = [&]() -> int {
        static constexpr int kSinglePool[] = {
            57,  // Space
            33,  // F
            19,  // R
            16,  // Q
            18,  // E
            46,  // C
            47,  // V
            44,  // Z
            45,  // X
        };
        for (int k : kSinglePool) {
            if (!usedKeys.count(k)) {
                usedKeys.insert(k);
                return k;
            }
        }
        return 0;
    };
    auto pickAnalogKeys = [&]() -> std::vector<int> {
        static constexpr int kPairPool[][2] = {
            {16, 18},  // Q / E
            {19, 33},  // R / F
            {44, 45},  // Z / X
            {46, 47},  // C / V
        };
        for (const auto& pair : kPairPool) {
            if (!usedKeys.count(pair[0]) && !usedKeys.count(pair[1])) {
                usedKeys.insert(pair[0]);
                usedKeys.insert(pair[1]);
                return {pair[0], pair[1]};
            }
        }
        return {0, 0};
    };

    // Stock RA2 drive controls: Forward (W/S = 17/31) and LeftRight (A/D = 30/32).
    if (result.driveComponents > 0) {
        addControl(bot, 0, 0, kCtrlAnalog, "Forward", {17, 31});
        addControl(bot, 1, 0, kCtrlAnalog, "LeftRight", {30, 32});
        usedKeys.insert(17);
        usedKeys.insert(31);
        usedKeys.insert(30);
        usedKeys.insert(32);

        for (const DriveSpinInfo& d : driveSpinMotors) {
            if (std::fabs(d.fwdCw) >= 0.05f) {
                if (d.fwdCw >= 0.f) {
                    setComponentControlLinks(bot, d.compIdx, 0, 0, "Spin Clockwise", "Spin Counter-clockwise");
                } else {
                    setComponentControlLinks(bot, d.compIdx, 0, 0, "Spin Counter-clockwise", "Spin Clockwise");
                }
            }
            if (std::fabs(d.tauYCw) >= 0.01f) {
                if (d.tauYCw >= 0.f) {
                    setComponentControlLinks(bot, d.compIdx, 1, 0, "Spin Clockwise", "Spin Counter-clockwise");
                } else {
                    setComponentControlLinks(bot, d.compIdx, 1, 0, "Spin Counter-clockwise", "Spin Clockwise");
                }
            }
        }
        for (int idx : steeringComps) {
            setComponentControlLinks(bot, idx, 0, 0, "Forward", "Backward");
            setComponentControlLinks(bot, idx, 1, 0, "Left", "Right");
        }
        for (int idx : hovercraftComps) {
            setComponentControlLinks(bot, idx, 0, 0, "Forward", "Backward");
            setComponentControlLinks(bot, idx, 1, 0, "Left", "Right");
        }
    }

    auto wireGroup = [&](const std::vector<int>& comps, int ctrlType, const std::string& label,
                         const std::string& posAct, const std::string& negAct) {
        if (comps.empty()) return;
        int col = 0, row = 0;
        if (!nextFreeCell(col, row)) return;
        const std::vector<int> keys = (ctrlType == kCtrlAnalog)
            ? pickAnalogKeys()
            : std::vector<int>{pickSingleKey()};
        if (addControl(bot, col, row, ctrlType, label, keys) < 0) return;
        for (int idx : comps) {
            setComponentControlLinks(bot, idx, col, row, posAct, negAct);
        }
    };

    wireGroup(weaponSpinMotors, kCtrlSwitch, "Spin", "On/Off Clockwise", "");
    wireGroup(burstMotors, kCtrlButton, "Fire", "Fire", "");
    wireGroup(burstPistons, kCtrlButton, burstMotors.empty() ? "Fire" : "Piston", "Fire", "");
    wireGroup(servoMotors, kCtrlAnalog, "Servo", "Spin Clockwise", "Spin Counter-clockwise");
    wireGroup(servoPistons, kCtrlAnalog, "ServoPiston", "Extend", "Retract");
    wireGroup(cannons, kCtrlButton, "Cannon", "Fire", "");
    wireGroup(flamethrowers, kCtrlButton, "Flame", "Fire burst", "");
    wireGroup(magnets, kCtrlAnalog, "Magnet", "Attract", "Repel");

    result.controlsCreated = static_cast<int>(bot.controls.size());
    result.linksCreated = static_cast<int>(bot.links.size());
    return result;
}

}  // namespace ra2::wiring
