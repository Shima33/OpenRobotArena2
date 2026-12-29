#include "formats/gib.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>

namespace ra2::gib {
namespace {

std::string trim(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

bool ieq(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

std::string normalizePath(std::string s) {
    for (char& ch : s) {
        if (ch == '\\') ch = '/';
    }
    return s;
}

bool matchKey(const std::string& line, const char* key, std::string& outVal) {
    const std::string k(key);
    if (line.size() < k.size()) return false;
    if (line.compare(0, k.size(), k) != 0) return false;
    if (line.size() == k.size()) {
        outVal.clear();
        return true;
    }
    if (!std::isspace(static_cast<unsigned char>(line[k.size()]))) return false;
    outVal = trim(line.substr(k.size()));
    return true;
}

bool parseDim(const std::string& val, GibDim& out) {
    std::istringstream iss(val);
    GibDim d{};
    if (!(iss >> d.x >> d.xRel >> d.y >> d.yRel)) return false;
    out = d;
    return true;
}

bool parseColor(const std::string& val, GibColor& out) {
    std::istringstream iss(val);
    GibColor c{};
    if (!(iss >> c.r >> c.g >> c.b >> c.a)) return false;
    out = c;
    return true;
}

std::string readFileText(const std::string& path) {
    if (path.empty()) return {};
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return {};
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

void applyRect(StatusMeterRect& dst, const GibWidget* w) {
    if (!w) return;
    dst.x = w->pos.x;
    dst.y = w->pos.y;
    if (w->size.xRel == 0 && w->size.x > 0.f) dst.w = w->size.x;
    if (w->size.yRel == 0 && w->size.y > 0.f) dst.h = w->size.y;
    dst.alignment = w->alignment;
    dst.alpha = std::clamp(w->foreColor.a, 0.f, 1.f);
    if (!w->filename.empty()) dst.filename = w->filename;
}

}  // namespace

const GibWidget* GibDocument::findByName(const std::string& name) const {
    for (const GibWidget& w : widgets) {
        if (ieq(w.name, name)) return &w;
    }
    return nullptr;
}

GibDocument parseGibText(const std::string& text) {
    GibDocument doc;
    std::istringstream iss(text);
    std::string raw;
    GibWidget cur;
    bool active = false;

    while (std::getline(iss, raw)) {
        if (!raw.empty() && raw.back() == '\r') raw.pop_back();
        const std::string line = trim(raw);
        if (line.empty()) continue;

        if (line.size() >= 2 && line.front() == '[' && line.back() == ']') {
            // Starting a new section replaces any uncommitted wrapper header (e.g. [Background]).
            cur = GibWidget{};
            cur.type = trim(line.substr(1, line.size() - 2));
            active = true;
            continue;
        }
        if (!active) continue;

        std::string val;
        if (matchKey(line, "Name", val)) {
            cur.name = val;
        } else if (matchKey(line, "_Filename", val)) {
            cur.filename = normalizePath(val);
        } else if (matchKey(line, "Position", val)) {
            parseDim(val, cur.pos);
        } else if (matchKey(line, "Size", val)) {
            parseDim(val, cur.size);
        } else if (matchKey(line, "Alignment", val)) {
            std::istringstream vs(val);
            int align = 0;
            if (vs >> align) cur.alignment = align;
        } else if (matchKey(line, "_ForeColor", val)) {
            parseColor(val, cur.foreColor);
        } else if (matchKey(line, "Visible", val)) {
            if (ieq(val, "true")) cur.visible = true;
            else if (ieq(val, "false")) cur.visible = false;
        } else if (matchKey(line, "NumChildren", val)) {
            doc.widgets.push_back(std::move(cur));
            cur = GibWidget{};
            active = false;
        }
    }
    return doc;
}

GibDocument loadGibFile(const std::string& path) {
    const std::string text = readFileText(path);
    if (text.empty()) return {};
    return parseGibText(text);
}

StatusMeterLayout parseStatusMeterLayout(const GibDocument& doc) {
    StatusMeterLayout out;
    if (const GibWidget* grp = doc.findByName("status group")) {
        if (grp->size.xRel == 0 && grp->size.x > 0.f &&
            grp->size.yRel == 0 && grp->size.y > 0.f) {
            out.width = grp->size.x;
            out.height = grp->size.y;
        }
    }
    if (const GibWidget* bg = doc.findByName("main background")) {
        if (!bg->filename.empty()) out.bgFilename = bg->filename;
    }
    applyRect(out.name, doc.findByName("name"));
    applyRect(out.points, doc.findByName("points"));
    applyRect(out.batteryBar, doc.findByName("battery bar"));
    applyRect(out.airBar, doc.findByName("air bar"));
    applyRect(out.armorBar, doc.findByName("armor bar"));
    applyRect(out.greenDot, doc.findByName("green dot"));
    applyRect(out.yellowDot, doc.findByName("yellow dot"));
    applyRect(out.redDot, doc.findByName("red dot"));
    return out;
}

StatusMeterLayout loadStatusMeterLayout(const std::string& path) {
    return parseStatusMeterLayout(loadGibFile(path));
}

ImmobilityCountdownLayout parseImmobilityCountdownLayout(const GibDocument& doc) {
    ImmobilityCountdownLayout out;
    bool haveGroupSize = false;
    if (const GibWidget* grp = doc.findByName("immobility countdown group")) {
        if (grp->size.xRel == 0 && grp->size.x > 0.f &&
            grp->size.yRel == 0 && grp->size.y > 0.f) {
            out.width = grp->size.x;
            out.height = grp->size.y;
            haveGroupSize = true;
        }
    }
    for (const GibWidget& w : doc.widgets) {
        if (ieq(w.type, "Image") && !w.filename.empty()) {
            out.bgFilename = w.filename;
            if (!haveGroupSize && w.size.xRel == 0 && w.size.x > 0.f &&
                w.size.yRel == 0 && w.size.y > 0.f) {
                out.width = w.size.x;
                out.height = w.size.y;
            }
            break;
        }
    }
    if (const GibWidget* txt = doc.findByName("immobile countdown")) {
        out.textX = txt->pos.x;
        out.textY = txt->pos.y;
        if (txt->size.xRel == 0 && txt->size.x > 0.f) out.textW = txt->size.x;
        if (txt->size.yRel == 0 && txt->size.y > 0.f) out.textH = txt->size.y;
        out.textAlign = txt->alignment;
    }
    return out;
}

ImmobilityCountdownLayout loadImmobilityCountdownLayout(const std::string& path) {
    return parseImmobilityCountdownLayout(loadGibFile(path));
}

}  // namespace ra2::gib
