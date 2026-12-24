#include "formats/bot.hpp"
#include "game/chassis_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <stdexcept>

namespace ra2 {
namespace {

class LineReader {
public:
    explicit LineReader(const std::vector<uint8_t>& b) : b_(b) {}

    std::string line() {
        if (p_ >= b_.size()) throw std::runtime_error("bot: unexpected end of file");
        size_t i = p_;
        while (i < b_.size() && b_[i] != '\n') ++i;
        size_t e = i;
        if (e > p_ && b_[e - 1] == '\r') --e;
        std::string s(reinterpret_cast<const char*>(b_.data() + p_), e - p_);
        p_ = i < b_.size() ? i + 1 : i;
        return s;
    }
    std::string peek() { size_t save = p_; std::string s = line(); p_ = save; return s; }
    int i() { return std::atoi(line().c_str()); }
    std::vector<float> floats() {
        std::istringstream ss(line());
        std::vector<float> v; float x;
        while (ss >> x) v.push_back(x);
        return v;
    }
    std::vector<float> floats(size_t n) {
        auto v = floats();
        if (v.size() != n) throw std::runtime_error("bot: expected " + std::to_string(n) + " floats at " + std::to_string(p_));
        return v;
    }
    std::vector<uint8_t> tga() {
        if (p_ + 18 > b_.size()) throw std::runtime_error("bot: truncated tga");
        const uint8_t* h = b_.data() + p_;
        int w = h[12] | (h[13] << 8), hh = h[14] | (h[15] << 8), bpp = h[16];
        if (h[2] != 2 || (bpp != 24 && bpp != 32) || w <= 0 || hh <= 0 || w > 4096 || hh > 4096)
            throw std::runtime_error("bot: bad embedded tga at " + std::to_string(p_));
        size_t n = 18 + static_cast<size_t>(w) * hh * bpp / 8;
        if (p_ + n > b_.size()) throw std::runtime_error("bot: truncated tga data");
        std::vector<uint8_t> out(b_.begin() + p_, b_.begin() + p_ + n);
        p_ += n;
        return out;
    }
    size_t pos() const { return p_; }
    size_t size() const { return b_.size(); }
private:
    const std::vector<uint8_t>& b_;
    size_t p_ = 0;
};

BotMesh readMesh(LineReader& r) {
    BotMesh m;
    std::istringstream hs(r.line());
    int flags, nv, ni, nf;
    hs >> flags >> nv >> ni >> nf;
    int ng = r.i();
    for (int k = 0; k < ng; ++k) r.line();
    if (r.line() != "RAW") throw std::runtime_error("bot: expected RAW");
    for (int k = 0; k < nv; ++k) { auto v = r.floats(3); m.normals.push_back({v[0], v[1], v[2]}); }
    for (int k = 0; k < nv; ++k) { auto v = r.floats(2); m.uvs.push_back(v[0]); m.uvs.push_back(v[1]); }
    for (int k = 0; k < nv; ++k) { auto v = r.floats(3); m.points.push_back({v[0], v[1], v[2]}); }
    for (int k = 0; k < ni; ++k) m.indices.push_back(r.i());
    return m;
}

void buildChassisFromPolys(const std::vector<Vec3>& bot, const std::vector<Vec3>& top, BotMesh& m) {
    auto addTri = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 n, float ua, float va, float ub, float vb, float uc, float vc) {
        int base = static_cast<int>(m.points.size());
        m.points.push_back(a); m.points.push_back(b); m.points.push_back(c);
        m.normals.push_back(n); m.normals.push_back(n); m.normals.push_back(n);
        m.uvs.push_back(ua); m.uvs.push_back(va);
        m.uvs.push_back(ub); m.uvs.push_back(vb);
        m.uvs.push_back(uc); m.uvs.push_back(vc);
        m.indices.push_back(base); m.indices.push_back(base + 1); m.indices.push_back(base + 2);
    };
    auto triangulateCap = [&](const std::vector<Vec3>& pts, Vec3 n) {
        if (pts.size() < 3) return;
        std::vector<int> idx(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) idx[i] = static_cast<int>(i);
        float area = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            const Vec3& p = pts[i], &q = pts[(i + 1) % pts.size()];
            area += p.x * q.z - q.x * p.z;
        }
        if (area < 0) std::reverse(idx.begin(), idx.end());
        auto ptInTri = [](Vec3 p, Vec3 a, Vec3 b, Vec3 c) {
            auto s = [](Vec3 p1, Vec3 p2, Vec3 p3) { return (p1.x - p3.x) * (p2.z - p3.z) - (p2.x - p3.x) * (p1.z - p3.z); };
            float d1 = s(p, a, b), d2 = s(p, b, c), d3 = s(p, c, a);
            return !((d1 < -1e-6f || d2 < -1e-6f || d3 < -1e-6f) && (d1 > 1e-6f || d2 > 1e-6f || d3 > 1e-6f));
        };
        int guard = 0;
        while (idx.size() > 3 && guard++ < 500) {
            bool clipped = false;
            for (size_t i = 0; i < idx.size(); ++i) {
                Vec3 a = pts[idx[(i + idx.size() - 1) % idx.size()]], b = pts[idx[i]], c = pts[idx[(i + 1) % idx.size()]];
                if ((b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x) <= 1e-7f) continue;
                bool inside = false;
                for (size_t j = 0; j < idx.size(); ++j) {
                    if (j == i || j == (i + idx.size() - 1) % idx.size() || j == (i + 1) % idx.size()) continue;
                    if (ptInTri(pts[idx[j]], a, b, c)) { inside = true; break; }
                }
                if (inside) continue;
                addTri(a, b, c, n, a.x * 0.4f + 0.5f, a.z * 0.4f + 0.5f, b.x * 0.4f + 0.5f, b.z * 0.4f + 0.5f, c.x * 0.4f + 0.5f, c.z * 0.4f + 0.5f);
                idx.erase(idx.begin() + static_cast<ptrdiff_t>(i));
                clipped = true;
                break;
            }
            if (!clipped) break;
        }
        if (idx.size() == 3) {
            Vec3 a = pts[idx[0]], b = pts[idx[1]], c = pts[idx[2]];
            addTri(a, b, c, n, a.x * 0.4f + 0.5f, a.z * 0.4f + 0.5f, b.x * 0.4f + 0.5f, b.z * 0.4f + 0.5f, c.x * 0.4f + 0.5f, c.z * 0.4f + 0.5f);
        }
    };
    triangulateCap(bot, {0, -1, 0});
    triangulateCap(top, {0, 1, 0});
    std::vector<Vec3> bPts = bot, tPts = top;
    {
        float area = 0.f;
        for (size_t i = 0; i < bPts.size(); ++i) {
            const Vec3 &p = bPts[i], &q = bPts[(i + 1) % bPts.size()];
            area += p.x * q.z - q.x * p.z;
        }
        if (area < 0.f) {
            std::reverse(bPts.begin(), bPts.end());
            std::reverse(tPts.begin(), tPts.end());
        }
    }
    size_t n = std::min(bPts.size(), tPts.size());
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        Vec3 b0 = bPts[i], b1 = bPts[j], t0 = tPts[i], t1 = tPts[j];
        Vec3 e1{b1.x - b0.x, b1.y - b0.y, b1.z - b0.z}, e2{t0.x - b0.x, t0.y - b0.y, t0.z - b0.z};
        Vec3 cr{e2.y * e1.z - e2.z * e1.y, e2.z * e1.x - e2.x * e1.z, e2.x * e1.y - e2.y * e1.x};
        float len = std::sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
        Vec3 sn = len > 1e-6f ? Vec3{cr.x / len, cr.y / len, cr.z / len} : Vec3{0, 0, 1};
        addTri(b0, b1, t1, sn, 0, 0, 1, 0, 1, 1);
        addTri(b0, t1, t0, sn, 0, 0, 1, 1, 0, 1);
    }
}

float computeMeshSurfaceArea(const BotMesh& m) {
    double area = 0.0;
    const size_t nv = m.points.size();
    for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
        const int i0 = m.indices[i], i1 = m.indices[i + 1], i2 = m.indices[i + 2];
        if (i0 < 0 || i1 < 0 || i2 < 0) continue;
        if (static_cast<size_t>(i0) >= nv || static_cast<size_t>(i1) >= nv || static_cast<size_t>(i2) >= nv) continue;
        const Vec3& p0 = m.points[i0];
        const Vec3& p1 = m.points[i1];
        const Vec3& p2 = m.points[i2];
        const double e1x = static_cast<double>(p1.x) - p0.x;
        const double e1y = static_cast<double>(p1.y) - p0.y;
        const double e1z = static_cast<double>(p1.z) - p0.z;
        const double e2x = static_cast<double>(p2.x) - p0.x;
        const double e2y = static_cast<double>(p2.y) - p0.y;
        const double e2z = static_cast<double>(p2.z) - p0.z;
        const double cx = e1y * e2z - e1z * e2y;
        const double cy = e1z * e2x - e1x * e2z;
        const double cz = e1x * e2y - e1y * e2x;
        area += 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
    }
    return static_cast<float>(area);
}

void parseBotArmorLine(const std::vector<float>& a, BotComponent& c) {
    c.armorId = 1;
    c.armorWeight = 12.f;
    c.armorStrength = 200.f;
    if (!a.empty()) c.armorId = static_cast<int>(a[0]);
    if (a.size() > 1 && a[1] > 0.f) c.armorWeight = a[1];
    if (a.size() > 3 && a[3] > 0.f) c.armorStrength = a[3];
}

void readChassis(LineReader& r, const std::string& ver, BotComponent& c,
                 size_t* outArmorStart = nullptr, size_t* outArmorEnd = nullptr,
                 size_t* outChassisStart = nullptr, size_t* outChassisEnd = nullptr,
                 size_t* outSkinStart = nullptr, size_t* outSkinEnd = nullptr) {
    if (outChassisStart) *outChassisStart = r.pos();
    int nb = r.i();
    std::vector<Vec3> botPoly;
    c.bottomPlate.clear();
    for (int k = 0; k < nb; ++k) {
        auto v = r.floats(2);
        c.bottomPlate.push_back({v[0], v[1]});
        botPoly.push_back({(v[0] - 500.f) * 0.0022f, 0.f, (500.f - v[1]) * 0.0022f});
    }
    int nt = r.i();
    std::vector<Vec3> topPoly;
    c.topPlate.clear();
    for (int k = 0; k < nt; ++k) {
        auto v = r.floats(2);
        c.topPlate.push_back({v[0], v[1]});
        topPoly.push_back({(v[0] - 500.f) * 0.0022f, 0.f, (500.f - v[1]) * 0.0022f});
    }
    auto hf = r.floats(2);
    {
        double a2 = 0;
        for (size_t k = 0; k < botPoly.size(); ++k) {
            const Vec3 &p = botPoly[k], &q = botPoly[(k + 1) % botPoly.size()];
            a2 += static_cast<double>(p.x) * q.z - static_cast<double>(q.x) * p.z;
        }
        c.footprint = static_cast<float>(std::fabs(a2) * 0.5);
    }
    float chHeight = hf[0];
    c.chassisHeight = chHeight;
    for (auto& p : topPoly) p.y = chHeight;
    c.hasMesh = r.line() == "true";
    if (c.hasMesh) c.mesh = readMesh(r);
    if (outSkinStart) *outSkinStart = r.pos();
    if (r.line() == "true") c.chassisTga = r.tga();
    if (outSkinEnd) *outSkinEnd = r.pos();
    if (!c.hasMesh) {
        if (outArmorStart) *outArmorStart = r.pos();
        parseBotArmorLine(r.floats(), c);
        if (outArmorEnd) *outArmorEnd = r.pos();
        if (outChassisEnd) *outChassisEnd = r.pos();
        if (nb >= 3 && nt >= 3) {
            c.height = chHeight;
            c.hasMesh = true;
            buildChassisFromPolys(botPoly, topPoly, c.mesh);
            c.surfaceArea = computeMeshSurfaceArea(c.mesh);
        }
        return;
    }
    if (r.peek() == "true" || r.peek() == "false") r.line();
    int ng = r.i();
    c.uvPolys.clear();
    c.uvPolys.reserve(ng > 0 ? static_cast<size_t>(ng) : size_t{0});
    for (int g = 0; g < ng; ++g) {
        int n = r.i();
        std::vector<BotPoint2> poly;
        if (n > 0) poly.reserve(static_cast<size_t>(n));
        for (int k = 0; k < n; ++k) {
            auto vf = r.floats();
            if (vf.size() >= 2) poly.push_back({vf[0], vf[1]});
        }
        c.uvPolys.push_back(std::move(poly));
    }
    int nr = r.i();
    c.uvRects.clear();
    c.uvRects.reserve(nr > 0 ? static_cast<size_t>(nr) : size_t{0});
    for (int k = 0; k < nr; ++k) {
        auto vf = r.floats();
        if (vf.size() >= 5) {
            c.uvRects.push_back({
                static_cast<int>(std::lround(vf[0])),
                static_cast<int>(std::lround(vf[1])),
                static_cast<int>(std::lround(vf[2])),
                static_cast<int>(std::lround(vf[3])),
                static_cast<int>(std::lround(vf[4])),
            });
        }
    }
    int nf = r.i();
    c.faceGroups.clear();
    c.faceGroups.reserve(nf > 0 ? static_cast<size_t>(nf) : size_t{0});
    for (int k = 0; k < nf; ++k) {
        const std::string fl = r.line();
        std::istringstream iss(fl);
        int gId = 0, v0 = 0, v1 = 0, v2 = 0;
        if (iss >> gId >> v0 >> v1 >> v2) {
            c.faceGroups.push_back({gId, v0, v1, v2});
        }
    }
    int nc = r.i(); for (int k = 0; k < nc; ++k) r.line();
    if (outArmorStart) *outArmorStart = r.pos();
    parseBotArmorLine(r.floats(), c);
    if (outArmorEnd) *outArmorEnd = r.pos();
    r.floats();
    if (ver == "1.11" || ver == "1.12") {
        int nn = r.i();
        for (int k = 0; k < nn; ++k) { r.floats(3); int n = r.i(); for (int j = 0; j < n; ++j) r.i(); }
    }
    if (outChassisEnd) *outChassisEnd = r.pos();
    c.surfaceArea = computeMeshSurfaceArea(c.mesh);
}

BotComponent readComponent(LineReader& r, const std::string& ver,
                            size_t* outArmorStart = nullptr, size_t* outArmorEnd = nullptr,
                            size_t* outChassisStart = nullptr, size_t* outChassisEnd = nullptr,
                            size_t* outSkinStart = nullptr, size_t* outSkinEnd = nullptr) {
    BotComponent c;
    c.parent = r.i(); c.parentMount = r.i(); c.mount = r.i();
    auto p = r.floats(3); c.pos = {p[0], p[1], p[2]};
    auto q = r.floats(4); for (int k = 0; k < 4; ++k) c.quat[k] = q[k];
    auto a = r.floats(2); c.angle = a[0]; c.height = a[1];
    c.type = r.line(); c.file = r.line();
    if (c.type == "Chassis") readChassis(r, ver, c, outArmorStart, outArmorEnd, outChassisStart, outChassisEnd, outSkinStart, outSkinEnd);
    else if (c.type == "BurstMotor") {
        auto b = r.floats(2);
        c.hasBurstLimits = true;
        c.burstStart = b[0];
        c.burstEnd = b[1];
    }
    else if (c.type == "SmartZone") c.smartZoneName = r.line();
    if (c.type != "Chassis" && r.peek() == "true") { r.line(); c.hasMesh = true; c.mesh = readMesh(r); }
    return c;
}

void appendControlsAndLinks(std::ostringstream& os, const Bot& bot) {
    auto cleanLine = [](const std::string& s) {
        std::string out;
        out.reserve(s.size());
        for (char c : s) {
            if (c != '\r' && c != '\n') out.push_back(c);
        }
        return out;
    };
    os << bot.controls.size() << "\n";
    for (const BotControl& c : bot.controls) {
        os << "Name: " << cleanLine(c.name) << "\n";
        os << c.kind[0] << " " << c.kind[1] << " " << c.kind[2] << "\n";
        const size_t numKeys = (c.kind[2] == 1) ? size_t{2} : size_t{1};
        os << numKeys << "\n";
        for (size_t k = 0; k < numKeys; ++k) {
            const int dik = (k < c.keys.size() && c.keys[k] > 0) ? c.keys[k] : 0;
            os << "0 0 " << dik << " 0 \n";
        }
    }
    os << bot.links.size() << "\n";
    for (const BotLink& l : bot.links) {
        os << l.component << "\n" << cleanLine(l.function) << "\n"
           << l.control << " " << l.axis << " " << l.invert << "\n";
    }
}

bool atomicWriteFile(const std::string& path, const std::vector<uint8_t>& out) {
    const std::string tmpPath = path + ".tmp";
    {
        std::ofstream wf(tmpPath, std::ios::binary | std::ios::trunc);
        if (!wf) return false;
        wf.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
        if (!wf.good()) {
            wf.close();
            std::error_code rmEc;
            std::filesystem::remove(tmpPath, rmEc);
            return false;
        }
    }
    std::error_code ec;
    std::filesystem::rename(tmpPath, path, ec);
    if (ec) {
        ec.clear();
        std::filesystem::remove(path, ec);
        ec.clear();
        std::filesystem::rename(tmpPath, path, ec);
        if (ec) {
            std::filesystem::remove(tmpPath, ec);
            return false;
        }
    }
    return true;
}

}  // namespace

Bot loadBot(const std::vector<uint8_t>& data) {
    LineReader r(data);
    Bot bot;
    bot.version = r.line();
    if (bot.version != "1.07" && bot.version != "1.08" && bot.version != "1.11" && bot.version != "1.12")
        throw std::runtime_error("bot: unsupported version " + bot.version);
    auto afterColon = [](const std::string& s) {
        size_t c = s.find(':');
        std::string v = c == std::string::npos ? s : s.substr(c + 1);
        size_t b = v.find_first_not_of(" \t");
        return b == std::string::npos ? std::string() : v.substr(b);
    };
    bot.name = afterColon(r.line());
    bot.weightClass = std::atoi(afterColon(r.line()).c_str());
    if (bot.version == "1.12") bot.isStandardBot = r.i();
    if (r.line() == "true") bot.thumbTga = r.tga();
    int n = r.i();
    for (int k = 0; k < n; ++k) bot.components.push_back(readComponent(r, bot.version));
    if (bot.version == "1.11" || bot.version == "1.12") {
        if (r.peek() == "true" || r.peek() == "false") r.line();
        auto o = r.floats();
        bot.orientation = o.empty() ? 0.f : o[0];
    }
    // Controls and links are best-effort: a malformed tail must not stop the bot from displaying.
    try {
        const int nc = r.i();
        for (int k = 0; k < nc; ++k) {
            BotControl c;
            std::string nm = r.line();
            size_t colon = nm.find(':');
            c.name = colon == std::string::npos ? nm : nm.substr(colon + 1);
            while (!c.name.empty() && c.name.front() == ' ') c.name.erase(c.name.begin());
            auto kd = r.floats();
            for (size_t j = 0; j < 3 && j < kd.size(); ++j) c.kind[j] = static_cast<int>(kd[j]);
            const int nb = r.i();
            for (int j = 0; j < nb; ++j) {
                auto b = r.floats();
                if (b.size() >= 2) c.keys.push_back(static_cast<int>(b[b.size() - 2]));
            }
            bot.controls.push_back(std::move(c));
        }
        const int nl = r.i();
        for (int k = 0; k < nl; ++k) {
            BotLink l;
            l.component = r.i();
            l.function = r.line();
            auto v = r.floats();
            if (v.size() >= 3) { l.control = static_cast<int>(v[0]); l.axis = static_cast<int>(v[1]); l.invert = static_cast<int>(v[2]); }
            bot.links.push_back(std::move(l));
        }
    } catch (const std::exception&) {
        bot.controls.clear();
        bot.links.clear();
    }
    return bot;
}

Bot loadBotFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return loadBot(data);
}

bool loadBotHeaderAndThumb(const std::string& path, std::string& outName, int& outWeightClass,
                           std::vector<uint8_t>& outThumbTga) {
    outName.clear();
    outWeightClass = 0;
    outThumbTga.clear();
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    // Read at most 128 KB — covers header + optional 128x128 32bpp TGA (~65.5 KB) without loading full meshes.
    constexpr size_t kMaxHeaderRead = 131072;
    std::vector<uint8_t> data(kMaxHeaderRead);
    f.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(kMaxHeaderRead));
    const std::streamsize got = f.gcount();
    if (got <= 0) return false;
    data.resize(static_cast<size_t>(got));
    try {
        LineReader r(data);
        const std::string version = r.line();
        if (version != "1.07" && version != "1.08" && version != "1.11" && version != "1.12")
            return false;
        auto afterColon = [](const std::string& s) {
            const size_t c = s.find(':');
            std::string v = (c == std::string::npos) ? s : s.substr(c + 1);
            const size_t b = v.find_first_not_of(" \t");
            return (b == std::string::npos) ? std::string() : v.substr(b);
        };
        outName = afterColon(r.line());
        outWeightClass = std::atoi(afterColon(r.line()).c_str());
        if (version == "1.12") (void)r.i();
        if (r.line() == "true") outThumbTga = r.tga();
        return true;
    } catch (const std::exception&) {
        outThumbTga.clear();
        return false;
    }
}

bool botHasChassisMesh(const Bot& bot) {
    for (const BotComponent& c : bot.components) {
        if (c.type == "Chassis" && c.hasMesh && !c.mesh.points.empty()) return true;
    }
    return false;
}

std::vector<uint8_t> encodeTga32TopDown(int width, int height, const uint8_t* rgbaTopDown) {
    if (width <= 0 || height <= 0 || !rgbaTopDown) return {};
    const size_t pxCount = static_cast<size_t>(width) * static_cast<size_t>(height);
    std::vector<uint8_t> out(18 + pxCount * 4, 0);
    out[2] = 2;  // uncompressed true-color
    out[12] = static_cast<uint8_t>(width & 0xFF);
    out[13] = static_cast<uint8_t>((width >> 8) & 0xFF);
    out[14] = static_cast<uint8_t>(height & 0xFF);
    out[15] = static_cast<uint8_t>((height >> 8) & 0xFF);
    out[16] = 32;  // bpp
    out[17] = 32;  // top-down origin descriptor (0x20)
    for (size_t i = 0; i < pxCount; ++i) {
        const uint8_t* s = rgbaTopDown + i * 4;
        uint8_t* d = out.data() + 18 + i * 4;
        d[0] = s[2];  // B
        d[1] = s[1];  // G
        d[2] = s[0];  // R
        d[3] = s[3];  // A
    }
    return out;
}

static std::string sanitizeBotLineText(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\r' || c == '\n') continue;
        out.push_back(c);
        if (static_cast<int>(out.size()) >= kMaxBotNameLen) break;
    }
    return out;
}

std::vector<uint8_t> makeBlankBotBytes(const std::string& name) {
    const std::string cleanName = sanitizeBotLineText(name);
    std::string txt;
    txt.reserve(160 + cleanName.size());
    txt += "1.12\n";
    txt += "Name: " + cleanName + "\n";
    txt += "Class: 0\n";
    txt += "1\n";
    txt += "false\n";
    txt += "1\n";
    txt += "-1\n";
    txt += "0\n";
    txt += "0\n";
    txt += "0 0 0\n";
    txt += "0 0 0 1\n";
    txt += "0 0\n";
    txt += "Chassis\n";
    txt += "\n";
    txt += "0\n";
    txt += "0\n";
    txt += "1 0\n";
    txt += "false\n";
    txt += "0\n";
    txt += "1 12 0 200 0\n";
    txt += "false\n";
    txt += "0\n";
    txt += "0\n";
    txt += "0\n";
    return std::vector<uint8_t>(txt.begin(), txt.end());
}

bool writeBlankBotFile(const std::string& path, const std::string& name) {
    std::error_code ec;
    const std::filesystem::path p(path);
    if (!p.parent_path().empty()) std::filesystem::create_directories(p.parent_path(), ec);
    const auto bytes = makeBlankBotBytes(name);
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return f.good();
}

bool updateBotOverviewFile(const std::string& path, const std::string& newName, int newWeightClass,
                           float newOrientation, const std::vector<uint8_t>* newThumbTga,
                           const BotArmorSpec* newArmor,
                           const std::vector<uint8_t>* newChassisTga) {
    std::vector<uint8_t> data;
    {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        data.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    if (data.empty()) return false;

    try {
        LineReader r(data);
        const std::string version = r.line();
        if (version != "1.07" && version != "1.08" && version != "1.11" && version != "1.12")
            return false;
        r.line();  // Name:
        r.line();  // Class:
        int isStandardBot = 1;
        if (version == "1.12") isStandardBot = r.i();
        std::vector<uint8_t> origThumb;
        if (r.line() == "true") origThumb = r.tga();

        const size_t componentsStart = r.pos();
        const int compCount = r.i();
        size_t armorStart = 0, armorEnd = 0;
        size_t skinStart = 0, skinEnd = 0;
        for (int k = 0; k < compCount; ++k) {
            size_t a0 = 0, a1 = 0, s0 = 0, s1 = 0;
            readComponent(r, version, &a0, &a1, nullptr, nullptr, &s0, &s1);
            if (a0 < a1 && armorStart == armorEnd) {
                armorStart = a0;
                armorEnd = a1;
            }
            if (s0 < s1 && skinStart == skinEnd) {
                skinStart = s0;
                skinEnd = s1;
            }
        }

        size_t orientStart = data.size();
        size_t orientEnd = data.size();
        if (version == "1.11" || version == "1.12") {
            if (r.pos() < r.size()) {
                const std::string pk = r.peek();
                if (pk == "true" || pk == "false") r.line();
                if (r.pos() < r.size()) {
                    orientStart = r.pos();
                    r.line();
                    orientEnd = r.pos();
                }
            }
        }

        const std::vector<uint8_t>* thumbPtr = nullptr;
        if (newThumbTga && !newThumbTga->empty()) thumbPtr = newThumbTga;
        else if (!origThumb.empty()) thumbPtr = &origThumb;

        std::ostringstream hdr;
        hdr << version << "\n";
        hdr << "Name: " << sanitizeBotLineText(newName) << "\n";
        hdr << "Class: " << newWeightClass << "\n";
        if (version == "1.12") hdr << isStandardBot << "\n";
        hdr << (thumbPtr ? "true\n" : "false\n");
        const std::string hdrStr = hdr.str();

        std::vector<uint8_t> out;
        out.reserve(data.size() + (thumbPtr ? thumbPtr->size() : 0) + 96);
        out.insert(out.end(), hdrStr.begin(), hdrStr.end());
        if (thumbPtr) out.insert(out.end(), thumbPtr->begin(), thumbPtr->end());

        // Build ordered, non-overlapping byte replacements within [componentsStart .. end).
        struct BytePatch { size_t start, end; std::vector<uint8_t> bytes; };
        std::vector<BytePatch> patches;
        if (newChassisTga && !newChassisTga->empty() && skinStart < skinEnd && skinStart >= componentsStart && skinEnd <= orientStart) {
            static const char kTrueLine[] = "true\n";
            std::vector<uint8_t> sb;
            sb.reserve(5 + newChassisTga->size());
            sb.insert(sb.end(), kTrueLine, kTrueLine + 5);
            sb.insert(sb.end(), newChassisTga->begin(), newChassisTga->end());
            patches.push_back({skinStart, skinEnd, std::move(sb)});
        }
        if (newArmor && armorStart < armorEnd && armorStart >= componentsStart && armorEnd <= orientStart) {
            std::ostringstream as;
            as << newArmor->id << ' ' << std::setprecision(6) << newArmor->weight << " 0 "
               << std::setprecision(6) << newArmor->strength << " 0\n";
            const std::string astr = as.str();
            patches.push_back({armorStart, armorEnd, std::vector<uint8_t>(astr.begin(), astr.end())});
        }
        if ((version == "1.11" || version == "1.12") && orientStart < orientEnd && orientStart >= componentsStart) {
            std::ostringstream os;
            os << std::setprecision(7) << newOrientation << "\n";
            const std::string ostr = os.str();
            patches.push_back({orientStart, orientEnd, std::vector<uint8_t>(ostr.begin(), ostr.end())});
        }
        std::sort(patches.begin(), patches.end(), [](const BytePatch& a, const BytePatch& b) {
            return a.start < b.start;
        });
        size_t cursor = componentsStart;
        for (const auto& pt : patches) {
            if (pt.start < cursor || pt.end > data.size()) continue;
            out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(cursor),
                       data.begin() + static_cast<ptrdiff_t>(pt.start));
            out.insert(out.end(), pt.bytes.begin(), pt.bytes.end());
            cursor = pt.end;
        }
        out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(cursor), data.end());

        const std::string tmpPath = path + ".tmp";
        {
            std::ofstream wf(tmpPath, std::ios::binary | std::ios::trunc);
            if (!wf) return false;
            wf.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
            if (!wf.good()) {
                wf.close();
                std::error_code rmEc;
                std::filesystem::remove(tmpPath, rmEc);
                return false;
            }
        }
        std::error_code ec;
        std::filesystem::rename(tmpPath, path, ec);
        if (ec) {
            // Windows rename may fail if target exists; remove and retry rename.
            ec.clear();
            std::filesystem::remove(path, ec);
            ec.clear();
            std::filesystem::rename(tmpPath, path, ec);
            if (ec) {
                std::filesystem::remove(tmpPath, ec);
                return false;
            }
        }
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool saveBotChassisStructureFile(const std::string& path,
                                 const std::vector<BotPoint2>& bottomBp,
                                 const std::vector<BotPoint2>& topBp,
                                 float heightM,
                                 const BotArmorSpec& armor,
                                 int newWeightClass) {
    chassis::BuiltChassis built;
    if (!chassis::buildChassisGeometry(bottomBp, topBp, heightM, built)) return false;

    std::vector<uint8_t> data;
    {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        data.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    if (data.empty()) return false;

    try {
        LineReader r(data);
        const std::string version = r.line();
        if (version != "1.07" && version != "1.08" && version != "1.11" && version != "1.12")
            return false;
        const size_t nameStart = r.pos();
        const std::string nameLine = r.line();
        (void)nameStart;
        const size_t classStart = r.pos();
        r.line();  // Class:
        const size_t classEnd = r.pos();
        int isStandardBot = 1;
        if (version == "1.12") isStandardBot = r.i();
        if (r.line() == "true") (void)r.tga();

        const int compCount = r.i();
        size_t chassisStart = 0, chassisEnd = 0;
        BotComponent origChassis;
        bool foundChassis = false;
        for (int k = 0; k < compCount; ++k) {
            size_t a0 = 0, a1 = 0, c0 = 0, c1 = 0;
            BotComponent comp = readComponent(r, version, &a0, &a1, &c0, &c1);
            if (!foundChassis && comp.type == "Chassis" && c0 < c1) {
                foundChassis = true;
                chassisStart = c0;
                chassisEnd = c1;
                origChassis = std::move(comp);
            }
        }
        if (!foundChassis || chassisStart >= chassisEnd || chassisEnd > data.size()) return false;

        // Preserve existing chassis skin TGA only if vertex count & face count match identically.
        const bool sameTopo = !origChassis.chassisTga.empty() &&
                              origChassis.mesh.points.size() == built.mesh.points.size() &&
                              origChassis.mesh.indices.size() == built.mesh.indices.size();
        const std::vector<uint8_t> skinTga = sameTopo
            ? origChassis.chassisTga
            : chassis::makeDefaultWhiteChassisSkinTga();

        const int nv = static_cast<int>(built.mesh.points.size());
        const int ni = static_cast<int>(built.mesh.indices.size());
        const int nf = ni / 3;

        std::ostringstream ch;
        ch << std::setprecision(6);
        ch << built.bottomBp.size() << "\n";
        for (const auto& p : built.bottomBp)
            ch << static_cast<int>(std::lround(p.x)) << " " << static_cast<int>(std::lround(p.y)) << "\n";
        ch << built.topBp.size() << "\n";
        for (const auto& p : built.topBp)
            ch << static_cast<int>(std::lround(p.x)) << " " << static_cast<int>(std::lround(p.y)) << "\n";
        ch << built.heightM << " " << nf << "\n";
        ch << "true\n";
        ch << "274 " << nv << " " << ni << " " << nf << "\n";
        ch << "1\n";
        ch << ni << " " << nf << " " << nv << " 0\n";
        ch << "RAW\n";
        for (const auto& nrm : built.mesh.normals) ch << nrm.x << " " << nrm.y << " " << nrm.z << "\n";
        for (int i = 0; i < nv; ++i)
            ch << built.mesh.uvs[static_cast<size_t>(i) * 2] << " "
               << built.mesh.uvs[static_cast<size_t>(i) * 2 + 1] << "\n";
        for (const auto& pt : built.mesh.points) ch << pt.x << " " << pt.y << " " << pt.z << "\n";
        for (int idx : built.mesh.indices) ch << idx << "\n";
        ch << "true\n";
        const std::string chHead = ch.str();

        std::ostringstream chTail;
        chTail << std::setprecision(6);
        chTail << "false\n";
        chTail << built.uvPolys.size() << "\n";
        for (const auto& poly : built.uvPolys) {
            chTail << poly.size() << "\n";
            for (const auto& pt : poly) chTail << pt.x << " " << pt.y << "\n";
        }
        chTail << built.uvRects.size() << "\n";
        for (const auto& rc : built.uvRects) {
            chTail << rc[0] << " " << rc[1] << " " << rc[2] << " " << rc[3] << " " << rc[4] << "\n";
        }
        chTail << built.faceGroups.size() << "\n";
        for (const auto& fg : built.faceGroups) {
            chTail << fg[0] << " " << fg[1] << " " << fg[2] << " " << fg[3] << "\n";
        }
        chTail << built.cornerGroups.size() << "\n";
        for (size_t gi = 0; gi < built.cornerGroups.size(); ++gi) {
            chTail << gi << " " << built.cornerGroups[gi].size();
            for (int vi : built.cornerGroups[gi]) chTail << " " << vi;
            chTail << " \n";
        }
        chTail << armor.id << " " << armor.weight << " 0 " << armor.strength << " 0\n";
        chTail << "1 1 1 1 0\n";
        if (version == "1.11" || version == "1.12") chTail << "0\n";
        const std::string chTailStr = chTail.str();

        const std::string classLine = "Class: " + std::to_string(newWeightClass) + "\n";

        std::vector<uint8_t> out;
        out.reserve(data.size() + chHead.size() + skinTga.size() + chTailStr.size() + 64);
        out.insert(out.end(), data.begin(), data.begin() + static_cast<ptrdiff_t>(classStart));
        out.insert(out.end(), classLine.begin(), classLine.end());
        out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(classEnd),
                   data.begin() + static_cast<ptrdiff_t>(chassisStart));
        out.insert(out.end(), chHead.begin(), chHead.end());
        out.insert(out.end(), skinTga.begin(), skinTga.end());
        out.insert(out.end(), chTailStr.begin(), chTailStr.end());
        out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(chassisEnd), data.end());

        (void)nameLine;
        (void)isStandardBot;
        const std::string tmpPath = path + ".tmp";
        {
            std::ofstream wf(tmpPath, std::ios::binary | std::ios::trunc);
            if (!wf) return false;
            wf.write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size()));
            if (!wf.good()) {
                wf.close();
                std::error_code rmEc;
                std::filesystem::remove(tmpPath, rmEc);
                return false;
            }
        }
        std::error_code ec;
        std::filesystem::rename(tmpPath, path, ec);
        if (ec) {
            ec.clear();
            std::filesystem::remove(path, ec);
            ec.clear();
            std::filesystem::rename(tmpPath, path, ec);
            if (ec) {
                std::filesystem::remove(tmpPath, ec);
                return false;
            }
        }
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool saveBotComponentsFile(const std::string& path, const Bot& bot, int newWeightClass) {
    if (bot.components.empty() || bot.components[0].type != "Chassis") return false;

    std::vector<uint8_t> data;
    {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        data.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    if (data.empty()) return false;

    try {
        LineReader r(data);
        const std::string version = r.line();
        if (version != "1.07" && version != "1.08" && version != "1.11" && version != "1.12")
            return false;
        r.line();  // Name:
        const size_t classStart = r.pos();
        r.line();  // Class:
        const size_t classEnd = r.pos();
        if (version == "1.12") (void)r.i();  // isStandardBot
        if (r.line() == "true") (void)r.tga();

        const size_t compCountStart = r.pos();
        const int compCount = r.i();
        if (compCount <= 0) return false;

        size_t chassisCompStart = 0, chassisCompEnd = 0;
        for (int k = 0; k < compCount; ++k) {
            const size_t c0 = r.pos();
            BotComponent comp = readComponent(r, version);
            const size_t c1 = r.pos();
            if (k == 0) {
                if (comp.type != "Chassis") return false;
                chassisCompStart = c0;
                chassisCompEnd = c1;
            }
        }
        const size_t afterComponentsPos = r.pos();

        // Preserve optional flag + orientation header verbatim; rewrite BOTH controls and links from `bot`.
        size_t controlsStart = data.size();
        bool hasOrientHeader = false;
        try {
            if (version == "1.11" || version == "1.12") {
                if (r.pos() < r.size()) {
                    const std::string pk = r.peek();
                    if (pk == "true" || pk == "false") r.line();
                    if (r.pos() < r.size()) {
                        (void)r.floats();  // orientation
                        controlsStart = r.pos();
                        hasOrientHeader = true;
                    }
                }
            } else {
                controlsStart = r.pos();
                hasOrientHeader = true;
            }
        } catch (const std::exception&) {
            controlsStart = data.size();
            hasOrientHeader = false;
        }

        std::ostringstream cs;
        cs << std::setprecision(7);
        cs << bot.components.size() << "\n";
        const std::string countStr = cs.str();

        std::ostringstream body;
        body << std::setprecision(7);
        for (size_t i = 1; i < bot.components.size(); ++i) {
            const BotComponent& c = bot.components[i];
            body << c.parent << "\n" << c.parentMount << "\n" << c.mount << "\n";
            body << c.pos.x << " " << c.pos.y << " " << c.pos.z << "\n";
            body << c.quat[0] << " " << c.quat[1] << " " << c.quat[2] << " " << c.quat[3] << "\n";
            body << c.angle << " " << c.height << "\n";
            body << c.type << "\n" << c.file << "\n";
            if (c.type == "BurstMotor") {
                body << c.burstStart << " " << c.burstEnd << "\n";
            } else if (c.type == "SmartZone") {
                body << c.smartZoneName << "\n";
            }
            if (c.hasMesh && !c.mesh.points.empty()) {
                const int nv = static_cast<int>(c.mesh.points.size());
                const int ni = static_cast<int>(c.mesh.indices.size());
                const int nf = ni / 3;
                body << "true\n";
                body << "274 " << nv << " " << ni << " " << nf << "\n";
                body << "1\n";
                body << ni << " " << nf << " " << nv << " 0\n";
                body << "RAW\n";
                for (const auto& nrm : c.mesh.normals) body << nrm.x << " " << nrm.y << " " << nrm.z << "\n";
                for (int vi = 0; vi < nv; ++vi) {
                    const float u = (static_cast<size_t>(vi) * 2 + 1 < c.mesh.uvs.size())
                        ? c.mesh.uvs[static_cast<size_t>(vi) * 2] : 0.f;
                    const float v = (static_cast<size_t>(vi) * 2 + 1 < c.mesh.uvs.size())
                        ? c.mesh.uvs[static_cast<size_t>(vi) * 2 + 1] : 0.f;
                    body << u << " " << v << "\n";
                }
                for (const auto& pt : c.mesh.points) body << pt.x << " " << pt.y << " " << pt.z << "\n";
                for (int idx : c.mesh.indices) body << idx << "\n";
            }
        }
        const std::string bodyStr = body.str();

        std::ostringstream ls;
        if (!hasOrientHeader && (version == "1.11" || version == "1.12")) {
            ls << "false\n" << std::setprecision(7) << bot.orientation << "\n";
        }
        appendControlsAndLinks(ls, bot);
        const std::string linksStr = ls.str();

        const std::string classLine = "Class: " + std::to_string(newWeightClass) + "\n";

        std::vector<uint8_t> out;
        out.reserve(data.size() + bodyStr.size() + linksStr.size() + 64);
        out.insert(out.end(), data.begin(), data.begin() + static_cast<ptrdiff_t>(classStart));
        out.insert(out.end(), classLine.begin(), classLine.end());
        out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(classEnd),
                   data.begin() + static_cast<ptrdiff_t>(compCountStart));
        out.insert(out.end(), countStr.begin(), countStr.end());
        out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(chassisCompStart),
                   data.begin() + static_cast<ptrdiff_t>(chassisCompEnd));
        out.insert(out.end(), bodyStr.begin(), bodyStr.end());
        if (hasOrientHeader && afterComponentsPos <= controlsStart && controlsStart <= data.size()) {
            out.insert(out.end(), data.begin() + static_cast<ptrdiff_t>(afterComponentsPos),
                       data.begin() + static_cast<ptrdiff_t>(controlsStart));
        }
        out.insert(out.end(), linksStr.begin(), linksStr.end());

        return atomicWriteFile(path, out);
    } catch (const std::exception&) {
        return false;
    }
}

bool saveBotWiringFile(const std::string& path, const Bot& bot) {
    std::vector<uint8_t> data;
    {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        data.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    if (data.empty()) return false;

    try {
        LineReader r(data);
        const std::string version = r.line();
        if (version != "1.07" && version != "1.08" && version != "1.11" && version != "1.12")
            return false;
        r.line();  // Name:
        r.line();  // Class:
        if (version == "1.12") (void)r.i();  // isStandardBot
        if (r.line() == "true") (void)r.tga();
        const int compCount = r.i();
        if (compCount <= 0) return false;
        for (int k = 0; k < compCount; ++k) {
            (void)readComponent(r, version);
        }

        size_t controlsStart = r.pos();
        bool hasOrientHeader = true;
        if (version == "1.11" || version == "1.12") {
            hasOrientHeader = false;
            if (r.pos() < r.size()) {
                const std::string pk = r.peek();
                if (pk == "true" || pk == "false") r.line();
                if (r.pos() < r.size()) {
                    (void)r.floats();  // orientation
                    controlsStart = r.pos();
                    hasOrientHeader = true;
                }
            }
        }
        if (controlsStart > data.size()) controlsStart = data.size();

        std::ostringstream tail;
        if (!hasOrientHeader && (version == "1.11" || version == "1.12")) {
            tail << "false\n" << std::setprecision(7) << bot.orientation << "\n";
        }
        appendControlsAndLinks(tail, bot);
        const std::string tailStr = tail.str();

        std::vector<uint8_t> out;
        out.reserve(controlsStart + tailStr.size() + 32);
        out.insert(out.end(), data.begin(), data.begin() + static_cast<ptrdiff_t>(controlsStart));
        out.insert(out.end(), tailStr.begin(), tailStr.end());
        return atomicWriteFile(path, out);
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace ra2
