#include "formats/gmf.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <functional>
#include <iterator>
#include <stdexcept>

#include "core/binreader.hpp"

namespace ra2 {
namespace {

struct Hdr { int t, v, v2; };

Hdr hdr(BinReader& r) { Hdr h; h.t = r.i(); h.v = r.i(); h.v2 = r.i(); return h; }

void expect(const Hdr& h, int t, int v, BinReader& r) {
    if (h.t != t || h.v != v)
        throw std::runtime_error("gmf: expected header " + std::to_string(t) + "/" + std::to_string(v) + " got " +
                                 std::to_string(h.t) + "/" + std::to_string(h.v) + " at " + std::to_string(r.pos()));
}

void rgb(BinReader& r, uint8_t out[3]) {
    out[0] = r.b(); out[1] = r.b(); out[2] = r.b(); r.skip(1);
}

void skipF(BinReader& r, int n) { for (int k = 0; k < n; ++k) r.f(); }

Mat4 nodeTm(BinReader& r) {
    while (r.peek() == 0) r.skip(1);
    Hdr h = hdr(r);
    expect(h, 17, 2, r);
    r.str();
    Mat4 m;
    for (int row = 0; row < 4; ++row)
        for (int c = 0; c < 3; ++c) m.m[row][c] = r.f();
    return m;
}

void textureList(BinReader& r, std::vector<GmfTexture>& out) {
    int count = r.i();
    for (int k = 0; k < count; ++k) {
        Hdr h = hdr(r);
        if (h.t != 15 || (h.v != 2 && h.v != 4)) throw std::runtime_error("gmf: bad texture header");
        r.str(); r.str();
        GmfTexture tex;
        tex.bitmap = r.str();
        r.f();
        tex.style = r.i();
        tex.type = r.i();
        tex.uo = r.f(); tex.vo = r.f();
        tex.ut = r.f(); tex.vt = r.f();
        tex.angle = r.f();
        skipF(r, 4);
        r.i(); r.f();
        r.i(); r.i(); r.i();
        tex.channel = r.i();
        if (r.i() > 0) {
            Hdr h2 = hdr(r);
            expect(h2, 14, 2, r);
            std::vector<GmfTexture> ignored;
            textureList(r, ignored);
        }
        out.push_back(std::move(tex));
    }
}

void materialList(BinReader& r, std::vector<GmfMaterial>& out) {
    int count = r.i();
    for (int k = 0; k < count; ++k) {
        Hdr h = hdr(r);
        expect(h, 8, 2, r);
        GmfMaterial m;
        m.ref = r.i(); m.name = r.str(); r.str();
        uint8_t amb[3], spec[3];
        rgb(r, amb); rgb(r, m.diffuse); rgb(r, spec);
        r.f(); r.f(); m.transp = r.f(); r.f();
        r.i(); r.f(); r.f(); m.prop = r.i(); r.i();
        if (r.i() > 0) {
            Hdr h2 = hdr(r);
            expect(h2, 14, 2, r);
            textureList(r, m.textures);
        }
        if (r.i() > 0) {
            Hdr h2 = hdr(r);
            expect(h2, 7, 2, r);
            materialList(r, m.sub);
        }
        out.push_back(std::move(m));
    }
}

Vec3 vec3(BinReader& r) { Vec3 v; v.x = r.f(); v.y = r.f(); v.z = r.f(); return v; }

GmfMesh meshData(BinReader& r) {
    Hdr h = hdr(r);
    if (h.t != 16 || (h.v != 2 && h.v != 4)) throw std::runtime_error("gmf: bad mesh header");
    GmfMesh m;
    r.i();
    int nv = r.i(), nf = r.i(), ntv = r.i(), ncv = r.i();
    m.material = r.i();
    for (int k = 0; k < nv; ++k) m.verts.push_back(vec3(r));
    for (int k = 0; k < nf; ++k) { std::array<int, 4> f; for (auto& x : f) x = r.i(); m.faces.push_back(f); }
    if (ntv > 0) {
        for (int k = 0; k < ntv; ++k) m.tverts.push_back(vec3(r));
        for (int k = 0; k < nf; ++k) { std::array<int, 3> f; for (auto& x : f) x = r.i(); m.tfaces.push_back(f); }
    }
    if (r.i()) {
        int channels = r.i();
        for (int c = 0; c < channels; ++c) {
            GmfUvChannel ch;
            ch.no = r.i();
            int nst = r.i(); r.i(); r.i(); r.skip(16);
            ch.tverts.reserve(std::max(0, nst));
            for (int k = 0; k < nst; ++k) ch.tverts.push_back(vec3(r));
            ch.tfaces.reserve(std::max(0, nf));
            for (int k = 0; k < nf; ++k) { std::array<int, 3> f; for (auto& x : f) x = r.i(); ch.tfaces.push_back(f); }
            m.uvChannels.push_back(std::move(ch));
        }
    }
    if (ncv > 0) {
        m.cverts.reserve(ncv);
        for (int k = 0; k < ncv; ++k) m.cverts.push_back(vec3(r));
        m.cfaces.reserve(std::max(0, nf));
        for (int k = 0; k < nf; ++k) { std::array<int, 3> f; for (auto& x : f) x = r.i(); m.cfaces.push_back(f); }
    }
    for (int k = 0; k < nf; ++k) {
        std::array<Vec3, 4> n;
        for (auto& v : n) v = vec3(r);
        m.normals.push_back(n);
    }
    m.backface = r.i();
    return m;
}

std::string parseAttachValue(const std::string& ud, const std::string& key) {
    std::string low;
    for (char c : ud) low += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    size_t p = 0;
    while ((p = low.find(key, p)) != std::string::npos) {
        size_t ls = p;
        while (ls > 0 && (low[ls - 1] == ' ' || low[ls - 1] == '\t')) --ls;
        bool lineStart = ls == 0 || low[ls - 1] == '\n' || low[ls - 1] == '\r';
        size_t q = p + key.size();
        while (q < low.size() && (low[q] == ' ' || low[q] == '\t')) ++q;
        if (lineStart && q < low.size() && low[q] == '=') {
            ++q;
            while (q < ud.size() && (ud[q] == ' ' || ud[q] == '\t')) ++q;
            size_t e = q;
            while (e < ud.size() && ud[e] != '\r' && ud[e] != '\n') ++e;
            while (e > q && (ud[e - 1] == ' ' || ud[e - 1] == '\t')) --e;
            return ud.substr(q, e - q);
        }
        p += key.size();
    }
    return {};
}

int parseAttachId(const std::string& ud) {
    std::string v = parseAttachValue(ud, "id");
    return v.empty() ? -1 : std::atoi(v.c_str());
}

std::string trimWs(std::string s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string normalizeNone(std::string s) {
    s = trimWs(std::move(s));
    if (s.size() == 6) {
        std::string low;
        for (char c : s) low += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (low == "<none>") return {};
    }
    return s;
}

void skipBodies(BinReader& r, GmfModel& model, int depth = 0) {
    int n = r.i();
    for (int k = 0; k < n; ++k) {
        Hdr h = hdr(r);
        expect(h, 32, 4, r);
        std::string bodyName = r.str();
        const float mass = r.f(), elasticity = r.f(), friction = r.f();
        r.f();  // optimizationLevel
        const bool unyield = r.i() != 0; const int u2 = r.i();
        std::string geoproxy = normalizeNone(r.str());
        const bool useDisp = r.b() != 0;
        const bool noColl = r.b() != 0;
        const bool inactive = r.b() != 0;
        std::string dispproxy = normalizeNone(r.str());
        Mat4 tm = nodeTm(r);
        const int u3 = r.i();
        GmfBodyTm btm;
        btm.name = bodyName;
        btm.geoproxy = geoproxy;
        btm.dispproxy = std::move(dispproxy);
        btm.tm = tm;
        btm.useDisp = useDisp;
        btm.noCollision = noColl;
        btm.inactive = inactive;
        btm.unyield = unyield;
        btm.isInfinitePlane = (u3 == 1);
        btm.isSubBody = (depth > 0);
        btm.shapeType = u2;
        btm.mass = mass;
        btm.elasticity = elasticity;
        btm.friction = friction;
        model.allBodies.push_back(std::move(btm));
        if (!geoproxy.empty()) {
            model.collisionProxies.push_back(geoproxy);
            GmfBody body{std::move(bodyName), std::move(geoproxy), tm};
            body.mass = mass; body.elasticity = elasticity; body.friction = friction;
            model.bodies.push_back(std::move(body));
        }
        if (r.i() > 0) {
            Hdr h2 = hdr(r);
            expect(h2, 33, 2, r);
            skipBodies(r, model, depth + 1);
        }
    }
}

// Physics-related objects are skipped unless needed for constraints/dashpots.
void skipPhysObject(BinReader& r, const Hdr& h, GmfModel& model) {
    std::string objName = r.str();
    const int t = h.t, v = h.v;
    if (t == 21 && v == 2) { nodeTm(r); r.str(); }
    else if (t == 25 && v == 2) { nodeTm(r); skipF(r, 3); }
    else if (t == 30 && v == 2) { skipF(r, 5); r.i(); r.b(); skipF(r, 2); r.b(); skipF(r, 2); r.b(); r.f(); r.i(); }
    else if (t == 31 && v == 4) {
        int ndis = r.i(); r.i();
        Hdr h2 = hdr(r); expect(h2, 33, 2, r);
        skipBodies(r, model);
        if (ndis > 0 && !r.eof()) {
            Hdr h3 = hdr(r); expect(h3, 51, 2, r);
            int n = r.i();
            for (int k = 0; k < n; ++k) {
                std::string b1 = trimWs(r.str());
                std::string b2 = trimWs(r.str());
                model.disabledPairs.push_back(GmfDisabledPair{std::move(b1), std::move(b2)});
            }
        }
    } else if (t == 42 && v == 3) {
        r.f(); r.str();
        if (r.i() > 0) {
            Hdr h2 = hdr(r); expect(h2, 44, 2, r);
            int n = r.i();
            if (n > 0) model.hasConstraints = true;
            for (int k = 0; k < n; ++k) {
                Hdr h3 = hdr(r);
                std::string cname = r.str(); nodeTm(r);
                std::string b1 = r.str(), b2 = r.str();
                if (h3.t == 47) {
                    GmfHinge hinge;
                    hinge.name = trimWs(std::move(cname));
                    hinge.b1 = trimWs(std::move(b1));
                    hinge.b2 = trimWs(std::move(b2));
                    hinge.point = vec3(r);
                    hinge.axis = vec3(r);
                    hinge.isLimited = r.b() != 0;
                    hinge.friction = r.f();
                    hinge.minLimit = r.f();
                    hinge.maxLimit = r.f();
                    model.hinges.push_back(std::move(hinge));
                }
                else if (h3.t == 46) {
                    GmfCarWheel cw;
                    cw.b1 = std::move(b1);
                    cw.b2 = std::move(b2);
                    cw.point = vec3(r);
                    cw.axis = vec3(r);
                    cw.susp = vec3(r);
                    skipF(r, 2); skipF(r, 3);
                    model.carWheels.push_back(std::move(cw));
                }
                else if (h3.t == 53) {
                    GmfPointConstraint pc;
                    pc.name = trimWs(std::move(cname));
                    pc.b1 = trimWs(std::move(b1));
                    pc.b2 = trimWs(std::move(b2));
                    pc.pivot1 = vec3(r);
                    pc.pivot2 = vec3(r);
                    model.pointConstraints.push_back(std::move(pc));
                }
                else throw std::runtime_error("gmf: unknown constraint " + std::to_string(h3.t));
            }
        }
    } else if (t == 48 || t == 49) {
        GmfDashpot dp;
        dp.type = t;
        dp.name = trimWs(std::move(objName));
        dp.tm = nodeTm(r);
        dp.b1 = trimWs(r.str());
        dp.b2 = trimWs(r.str());
        dp.strength = r.f();
        dp.damping = r.f();
        dp.flag = r.b() != 0;
        skipF(r, t == 48 ? 8 : 4);
        model.dashpots.push_back(std::move(dp));
    } else {
        throw std::runtime_error("gmf: unhandled object type " + std::to_string(t) + "/" + std::to_string(v));
    }
}

// A geometry object's tm is relative to its named parent: world = tm * parent world.
// Names can repeat (a child may share its parent's name), so a parent is never the object itself.
void resolveParents(GmfModel& model) {
    auto& objs = model.objects;
    const size_t n = objs.size();
    std::vector<int> parentOf(n, -1);
    for (size_t i = 0; i < n; ++i) {
        if (objs[i].parent.empty()) continue;
        for (size_t j = 0; j < n; ++j)
            if (j != i && (objs[j].type == 2 || objs[j].type == 24) && objs[j].name == objs[i].parent) { parentOf[i] = static_cast<int>(j); break; }
    }
    std::vector<int> state(n, 0);  // 0 unresolved, 1 in progress, 2 done
    std::vector<Mat4> world(n);
    auto resolve = [&](auto&& self, size_t i) -> void {
        if (state[i] == 2) return;
        if (state[i] == 1) return;  // cycle: leave as is
        state[i] = 1;
        world[i] = objs[i].tm;
        if (parentOf[i] >= 0) {
            self(self, static_cast<size_t>(parentOf[i]));
            world[i] = objs[i].tm * world[parentOf[i]];
        }
        state[i] = 2;
    };
    for (size_t i = 0; i < n; ++i) resolve(resolve, i);
    for (size_t i = 0; i < n; ++i) objs[i].tm = world[i];
}

void objectList(BinReader& r, GmfModel& model, bool ra1) {
    int count = r.i();
    for (int k = 0; k < count; ++k) {
        if (r.eof()) break;  // Matches retail FUN_005be8b0: stop cleanly at EOF on object boundary (e.g. sircenter.GMF).
        Hdr h = hdr(r);
        const bool geom = (h.t == 2 && (h.v == 2 || h.v == 4)) || (h.t == 24 && h.v == 2);
        if (geom) {
            GmfObject o;
            o.type = h.t;
            o.name = r.str();
            if (h.t != 24 && !ra1) { o.parent = r.str(); r.b(); }
            o.tm = nodeTm(r);
            o.localTm = o.tm;
            o.mesh = meshData(r);
            model.objects.push_back(std::move(o));
        } else if (h.t == 21 && h.v == 2) {
            GmfObject o;
            o.type = 21;
            o.name = r.str();
            o.tm = nodeTm(r);
            // Match retail FUN_0051ee80 (matrix -> quaternion) when an attach point carries a
            // left-handed (det < 0) basis, such as Point08 in DSL-IRL/2.2 pneuburst1..5.gmf.
            // Strict tr > 0.0f (matching D3DXQuaternionRotationMatrix) is critical because Point08
            // has exact tr == 0.0f: the else branch produces q = (0.5, 0.5, -0.5, -0.5) ->
            // [[0, -1, 0], [0, 0, 1], [-1, 0, 0]], whereas tr >= 0.0f flips it by 180 deg.
            {
                auto& m = o.tm.m;
                const float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
                const float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
                const float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
                const float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
                if (det < 0.0f) {
                    const float tr = m[0][0] + m[1][1] + m[2][2];
                    float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
                    if (tr > 0.0f) {
                        const float s = std::sqrt(tr + 1.0f);
                        qw = 0.5f * s;
                        const float inv = (s > 1e-8f) ? (0.5f / s) : 0.0f;
                        qx = (m[1][2] - m[2][1]) * inv;
                        qy = (m[2][0] - m[0][2]) * inv;
                        qz = (m[0][1] - m[1][0]) * inv;
                    } else {
                        static constexpr int kNext[3] = {1, 2, 0};
                        int i = (m[1][1] > m[0][0]) ? 1 : 0;
                        if (m[2][2] > m[i][i]) i = 2;
                        const int j = kNext[i];
                        const int k = kNext[j];
                        const float s = std::sqrt((m[i][i] - (m[j][j] + m[k][k])) + 1.0f);
                        float q[3] = {0.0f, 0.0f, 0.0f};
                        q[i] = 0.5f * s;
                        const float inv = (s > 1e-8f) ? (0.5f / s) : 0.0f;
                        qw = (m[j][k] - m[k][j]) * inv;
                        q[j] = (m[i][j] + m[j][i]) * inv;
                        q[k] = (m[i][k] + m[k][i]) * inv;
                        qx = q[0]; qy = q[1]; qz = q[2];
                    }
                    const float qLen = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
                    if (qLen > 1e-8f) {
                        const float n = 1.0f / qLen;
                        qx *= n; qy *= n; qz *= n; qw *= n;
                    }
                    const float tx = m[3][0], ty = m[3][1], tz = m[3][2];
                    o.tm = fromQuat(qx, qy, qz, qw);
                    o.tm.m[3][0] = tx;
                    o.tm.m[3][1] = ty;
                    o.tm.m[3][2] = tz;
                }
            }
            o.localTm = o.tm;
            std::string ud = r.str();
            o.attachId = parseAttachId(ud);
            o.attachHost = parseAttachValue(ud, "host");
            o.attachType = parseAttachValue(ud, "type");
            o.attachKind = parseAttachValue(ud, "attach");
            model.objects.push_back(std::move(o));
        } else if (h.t == 5 && (h.v == 2 || h.v == 3)) {
            r.str(); nodeTm(r);
            if (r.i()) nodeTm(r);
            r.i(); r.i(); r.i(); uint8_t c[3]; rgb(r, c);
            skipF(r, 6); r.f(); r.i();
        } else if (h.t == 4 && h.v == 2) {
            r.str(); nodeTm(r);
            if (r.i()) nodeTm(r);
            r.i(); skipF(r, 6);
        } else {
            skipPhysObject(r, h, model);
        }
    }
    r.skipUpTo(8);
    resolveParents(model);
}

}  // namespace

const GmfObject* GmfModel::attachPoint(int id) const {
    const GmfObject* first = nullptr;
    for (const auto& o : objects) {
        if (o.type == 21) {
            if (!first) first = &o;
            if (o.attachId == id) return &o;
        }
    }
    return first;
}

namespace {

bool ieqGmf(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

}  // namespace

Vec3 GmfModel::canonicalMotorAxis(const GmfHinge& hg) const {
    // Retail HingeController::Tick() (0x00481450) checks the hinge axis in Body2's local frame
    // (hkHinge+0x60..+0x68 = m_axisB) and negates motor velocity when any component < -0.5f.
    Vec3 axisB = hg.axis;
    const float len = std::sqrt(axisB.x * axisB.x + axisB.y * axisB.y + axisB.z * axisB.z);
    if (len > 1e-6f) {
        axisB = {axisB.x / len, axisB.y / len, axisB.z / len};
    }
    for (const GmfBodyTm& b : allBodies) {
        if (ieqGmf(b.name, hg.b2)) {
            const Mat4 r = orthonormalizeRigid(b.tm);
            // Row-vector convention: model = local * R => local = model * R^T.
            axisB = {
                axisB.x * r.m[0][0] + axisB.y * r.m[0][1] + axisB.z * r.m[0][2],
                axisB.x * r.m[1][0] + axisB.y * r.m[1][1] + axisB.z * r.m[1][2],
                axisB.x * r.m[2][0] + axisB.y * r.m[2][1] + axisB.z * r.m[2][2],
            };
            break;
        }
    }
    if (axisB.x < -0.5f || axisB.y < -0.5f || axisB.z < -0.5f) {
        return {-hg.axis.x, -hg.axis.y, -hg.axis.z};
    }
    return hg.axis;
}

Vec3 GmfModel::canonicalMotorAxis(const GmfHinge& hg, bool mountedOnB2, const Mat4& partWorld) const {
    if (!mountedOnB2) return canonicalMotorAxis(hg);
    // When mountedOnB2, Body2 is welded into the chassis rigid body, so retail 0x00481450 checks
    // m_axisB = partWorld rotation * hg.axis (in chassis/robot-model space).
    // Body1 (free) relative to Body2 (fixed) also negates once:
    //   retailFlip == true  => (-1) * (-1) = +hg.axis
    //   retailFlip == false => (-1) * (+1) = -hg.axis
    const Vec3 axisB{
        hg.axis.x * partWorld.m[0][0] + hg.axis.y * partWorld.m[1][0] + hg.axis.z * partWorld.m[2][0],
        hg.axis.x * partWorld.m[0][1] + hg.axis.y * partWorld.m[1][1] + hg.axis.z * partWorld.m[2][1],
        hg.axis.x * partWorld.m[0][2] + hg.axis.y * partWorld.m[1][2] + hg.axis.z * partWorld.m[2][2],
    };
    const bool retailFlip = (axisB.x < -0.5f || axisB.y < -0.5f || axisB.z < -0.5f);
    return retailFlip ? hg.axis : Vec3{-hg.axis.x, -hg.axis.y, -hg.axis.z};
}

namespace {

Mat4 resolveObjectTmImpl(const GmfModel& model, const GmfObject& o, int depth) {
    if (o.type != 2 && o.type != 24) return o.tm;

    // Pass 1: body display mesh (matches FUN_004afd30).
    // Both root and compound sub-bodies use their authoritative RIGIDBODY NodeTM (b.tm),
    // orthonormalized to strip non-unit export scale and ignore stale OBJ2 parent helpers.
    for (const GmfBodyTm& b : model.allBodies) {
        const std::string& dispName = b.useDisp ? b.dispproxy : b.name;
        if (!dispName.empty() && ieqGmf(dispName, o.name)) {
            return orthonormalizeRigid(b.tm);
        }
    }

    // Pass 2: body collision mesh (matches FUN_004afd30).
    for (const GmfBodyTm& b : model.allBodies) {
        const std::string& colName =
            ((b.shapeType == 3 || b.shapeType == 6) && !b.geoproxy.empty()) ? b.geoproxy : b.name;
        if (!colName.empty() && ieqGmf(colName, o.name)) {
            return orthonormalizeRigid(b.tm);
        }
    }

    // Pass 3: child visual sub-mesh parented to a display/body mesh.
    if (!o.parent.empty() && depth < 16) {
        for (const GmfObject& pObj : model.objects) {
            if ((pObj.type == 2 || pObj.type == 24) && &pObj != &o && ieqGmf(pObj.name, o.parent)) {
                return o.localTm * resolveObjectTmImpl(model, pObj, depth + 1);
            }
        }
    }

    return o.tm;
}

}  // namespace

Mat4 GmfModel::resolveObjectTm(const GmfObject& o) const {
    return resolveObjectTmImpl(*this, o, 0);
}

bool GmfModel::isHiddenBodyCollisionMesh(const GmfObject& o) const {
    if ((o.type != 2 && o.type != 24) || o.name.empty()) return false;
    bool overridden = false;
    for (const GmfBodyTm& b : allBodies) {
        if (b.useDisp && ieqGmf(b.name, o.name) && !ieqGmf(b.dispproxy, o.name)) {
            overridden = true;
            break;
        }
    }
    if (!overridden) return false;
    for (const GmfBodyTm& b2 : allBodies) {
        if ((!b2.useDisp && ieqGmf(b2.name, o.name)) ||
            (b2.useDisp && !b2.dispproxy.empty() && ieqGmf(b2.dispproxy, o.name))) {
            return false;
        }
    }
    return true;
}

std::vector<GmfVisualInstance> resolveArenaVisualInstances(const GmfModel& model) {
    std::vector<GmfVisualInstance> out;
    const size_t nObj = model.objects.size();
    std::vector<bool> touchedObj(nObj, false);

    auto isGeom = [](const GmfObject& o) { return o.type == 2 || o.type == 24; };

    for (size_t bi = 0; bi < model.allBodies.size(); ++bi) {
        const GmfBodyTm& b = model.allBodies[bi];
        if (b.isInfinitePlane) continue;

        const std::string& colName =
            ((b.shapeType == 3 || b.shapeType == 6) && !b.geoproxy.empty()) ? b.geoproxy : b.name;
        if (!colName.empty()) {
            for (size_t oi = 0; oi < nObj; ++oi) {
                if (isGeom(model.objects[oi]) && ieqGmf(model.objects[oi].name, colName)) {
                    touchedObj[oi] = true;
                }
            }
        }

        const std::string dispName =
            (b.isSubBody && b.useDisp) ? std::string() : (b.useDisp ? b.dispproxy : b.name);
        if (dispName.empty()) continue;

        const Mat4 bodyWorld = orthonormalizeRigid(b.tm);

        // Direct display match (retail 0x004b0186): break on FIRST matching OBJ2.
        int directMatchOi = -1;
        for (size_t oi = 0; oi < nObj; ++oi) {
            const GmfObject& o = model.objects[oi];
            if (isGeom(o) && ieqGmf(o.name, dispName)) {
                directMatchOi = static_cast<int>(oi);
                touchedObj[oi] = true;
                if (!o.mesh.faces.empty()) {
                    out.push_back(GmfVisualInstance{directMatchOi, static_cast<int>(bi), bodyWorld});
                }
                break;
            }
        }

        // Child match (retail 0x004b02aa): ONLY when useDisp is set on a root body.
        if (b.useDisp && !b.isSubBody) {
            for (size_t ci = 0; ci < nObj; ++ci) {
                if (static_cast<int>(ci) == directMatchOi) continue;
                const GmfObject& child = model.objects[ci];
                if (!isGeom(child) || child.parent.empty()) continue;

                Mat4 localToDisp = child.localTm;
                std::string curParent = child.parent;
                size_t curIdx = ci;
                bool matched = false;
                for (int depth = 0; depth < 16; ++depth) {
                    if (ieqGmf(curParent, dispName)) {
                        matched = true;
                        break;
                    }
                    int nextIdx = -1;
                    for (size_t pi = 0; pi < nObj; ++pi) {
                        if (pi == curIdx) continue;
                        const GmfObject& pObj = model.objects[pi];
                        if (isGeom(pObj) && ieqGmf(pObj.name, curParent)) {
                            nextIdx = static_cast<int>(pi);
                            break;
                        }
                    }
                    if (nextIdx < 0) break;
                    const GmfObject& pObj = model.objects[static_cast<size_t>(nextIdx)];
                    localToDisp = localToDisp * pObj.localTm;
                    if (pObj.parent.empty()) break;
                    curParent = pObj.parent;
                    curIdx = static_cast<size_t>(nextIdx);
                }
                if (!matched) continue;
                touchedObj[ci] = true;
                if (!child.mesh.faces.empty()) {
                    out.push_back(GmfVisualInstance{
                        static_cast<int>(ci), static_cast<int>(bi), localToDisp * bodyWorld});
                }
            }
        }
    }

    // Loose visual fallback: preserve unreferenced non-hidden OBJ2 meshes (e.g. lightflares, zero-body arenas).
    for (size_t oi = 0; oi < nObj; ++oi) {
        if (touchedObj[oi]) continue;
        const GmfObject& o = model.objects[oi];
        if (!isGeom(o) || o.mesh.faces.empty()) continue;
        if (model.isHiddenBodyCollisionMesh(o)) continue;
        out.push_back(GmfVisualInstance{static_cast<int>(oi), -1, o.tm});
    }

    return out;
}

const GmfTexture* GmfMaterial::findDiffuse() const {
    for (const auto& t : textures)
        if (!t.bitmap.empty() && t.style == 1) return &t;
    for (const auto& t : textures)
        if (!t.bitmap.empty() && t.style != 5 && t.style != 6) return &t;
    return nullptr;
}

const GmfTexture* GmfMaterial::findLightmap() const {
    for (const auto& t : textures)
        if (!t.bitmap.empty() && t.style == 5) return &t;
    return nullptr;
}

bool GmfMaterial::hasOpacityMap() const {
    for (const auto& t : textures)
        if (!t.bitmap.empty() && t.style == 6) return true;
    return false;
}

size_t GmfMaterial::subIndex(int faceMatId) const {
    if (sub.empty()) return 0;
    for (size_t i = 0; i < sub.size(); ++i)
        if (sub[i].ref == faceMatId) return i;
    return sub.size() > 1 ? (static_cast<size_t>(std::max(0, faceMatId)) % sub.size()) : 0;
}

const GmfUvChannel* GmfMesh::findUvChannel(int channelNo) const {
    for (const auto& ch : uvChannels)
        if (ch.no == channelNo) return &ch;
    return nullptr;
}

const GmfMaterial* GmfModel::findMaterial(int ref) const {
    for (const auto& m : materials)
        if (m.ref == ref) return &m;
    return ref >= 0 && ref < static_cast<int>(materials.size()) ? &materials[ref] : nullptr;
}

GmfModel loadGmf(const std::vector<uint8_t>& data) {
    if (data.size() < 7 || data[0] != 'G' || data[1] != 'M' || data[2] != 'I')
        throw std::runtime_error("gmf: bad magic");
    BinReader r(data.data(), data.size(), 3);
    GmfModel model;
    r.i();  // version
    bool ra1 = false;
    while (r.pos() + 12 <= data.size()) {
        Hdr h = hdr(r);
        if ((h.t == 1 || h.t == 2 || h.t == 3) && h.v == 0) {
            ra1 = h.t == 2 || h.t == 3;
        } else if (h.t == 1 && h.v == 2) {
            r.str(); r.i(); r.i(); r.i(); r.i();
            uint8_t c[3]; rgb(r, c); rgb(r, c);
        } else if (h.t == 7 && h.v == 2) {
            materialList(r, model.materials);
        } else if (h.t == 18 && h.v == 2) {
            objectList(r, model, ra1);
        } else {
            throw std::runtime_error("gmf: unexpected top-level header " + std::to_string(h.t) + "/" +
                                     std::to_string(h.v) + " at " + std::to_string(r.pos()));
        }
    }
    return model;
}

GmfModel loadGmfFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return loadGmf(data);
}

}  // namespace ra2
