#include "formats/bot.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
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

void readChassis(LineReader& r, const std::string& ver, BotComponent& c) {
    int nb = r.i();
    std::vector<Vec3> botPoly;
    for (int k = 0; k < nb; ++k) { auto v = r.floats(2); botPoly.push_back({(v[0] - 500.f) * 0.0022f, 0.f, (500.f - v[1]) * 0.0022f}); }
    int nt = r.i();
    std::vector<Vec3> topPoly;
    for (int k = 0; k < nt; ++k) { auto v = r.floats(2); topPoly.push_back({(v[0] - 500.f) * 0.0022f, 0.f, (500.f - v[1]) * 0.0022f}); }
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
    for (auto& p : topPoly) p.y = chHeight;
    c.hasMesh = r.line() == "true";
    if (c.hasMesh) c.mesh = readMesh(r);
    if (r.line() == "true") c.chassisTga = r.tga();
    if (!c.hasMesh) {
        parseBotArmorLine(r.floats(), c);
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
    for (int g = 0; g < ng; ++g) { int n = r.i(); for (int k = 0; k < n; ++k) r.floats(); }
    int nr = r.i(); for (int k = 0; k < nr; ++k) r.floats();
    int nf = r.i(); for (int k = 0; k < nf; ++k) r.line();
    int nc = r.i(); for (int k = 0; k < nc; ++k) r.line();
    parseBotArmorLine(r.floats(), c);
    r.floats();
    if (ver == "1.11" || ver == "1.12") {
        int nn = r.i();
        for (int k = 0; k < nn; ++k) { r.floats(3); int n = r.i(); for (int j = 0; j < n; ++j) r.i(); }
    }
    c.surfaceArea = computeMeshSurfaceArea(c.mesh);
}

BotComponent readComponent(LineReader& r, const std::string& ver) {
    BotComponent c;
    c.parent = r.i(); c.parentMount = r.i(); c.mount = r.i();
    auto p = r.floats(3); c.pos = {p[0], p[1], p[2]};
    auto q = r.floats(4); for (int k = 0; k < 4; ++k) c.quat[k] = q[k];
    auto a = r.floats(2); c.angle = a[0]; c.height = a[1];
    c.type = r.line(); c.file = r.line();
    if (c.type == "Chassis") readChassis(r, ver, c);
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
    if (bot.version == "1.12") r.i();
    if (r.line() == "true") r.tga();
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

}  // namespace ra2
