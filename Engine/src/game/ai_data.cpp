#include "game/ai_data.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <variant>

namespace ra2 {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string lowStr(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

std::string trimStr(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::vector<std::vector<std::string>> readTsv(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> cols;
        size_t start = 0;
        for (;;) {
            size_t tab = line.find('\t', start);
            cols.push_back(line.substr(start, tab == std::string::npos ? std::string::npos : tab - start));
            if (tab == std::string::npos) break;
            start = tab + 1;
        }
        rows.push_back(std::move(cols));
    }
    return rows;
}

std::optional<float> optFloat(const std::vector<std::string>& c, size_t i) {
    if (i >= c.size() || c[i].empty()) return std::nullopt;
    return static_cast<float>(std::atof(c[i].c_str()));
}

void pushUniqueLow(std::vector<std::string>& dst, const std::string& val) {
    const std::string lv = lowStr(trimStr(val));
    if (lv.empty()) return;
    if (std::find(dst.begin(), dst.end(), lv) == dst.end()) dst.push_back(lv);
}

std::string stripPyCommentsPreserveNewlines(const std::string& raw, bool keepNewlines) {
    std::string out;
    out.reserve(raw.size());
    std::istringstream in(raw);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        char q = 0;
        for (size_t i = 0; i < line.size(); ++i) {
            const char ch = line[i];
            if (q) {
                if (ch == '\\' && i + 1 < line.size()) {
                    ++i;
                    continue;
                }
                if (ch == q) q = 0;
            } else {
                if (ch == '\'' || ch == '"') q = ch;
                else if (ch == '#') {
                    line.resize(i);
                    break;
                }
            }
        }
        out += line;
        out.push_back(keepNewlines ? '\n' : ' ');
    }
    return out;
}

// Mini Python literal + math.pi expression parser for AI/Bindings.py list.append(...) entries.
struct PyVal {
    enum Kind { kNone, kBool, kNum, kStr, kSeq, kDict } kind = kNone;
    bool bval = false;
    double num = 0.0;
    std::string str;
    std::vector<PyVal> seq;
    std::vector<std::pair<std::string, PyVal>> dict;

    std::optional<double> asNum() const {
        if (kind == kNum) return num;
        if (kind == kBool) return bval ? 1.0 : 0.0;
        return std::nullopt;
    }
    bool asBool() const {
        if (kind == kBool) return bval;
        if (kind == kNum) return num != 0.0;
        if (kind == kStr) {
            const std::string l = lowStr(str);
            return l == "true" || l == "1";
        }
        return false;
    }
    std::string summaryStr() const {
        if (kind == kStr) return str;
        if (kind == kBool) return bval ? "True" : "False";
        if (kind == kNum) {
            std::ostringstream os;
            os << num;
            return os.str();
        }
        if (kind == kSeq) {
            std::string s;
            for (size_t i = 0; i < seq.size(); ++i) {
                if (i) s += ",";
                s += seq[i].summaryStr();
            }
            return s;
        }
        return "";
    }
};

struct PyParser {
    const std::string& src;
    size_t pos = 0;

    void skipWs() {
        while (pos < src.size() && std::isspace(static_cast<unsigned char>(src[pos]))) ++pos;
    }
    char peek() {
        skipWs();
        return pos < src.size() ? src[pos] : '\0';
    }
    bool match(char c) {
        if (peek() == c) {
            ++pos;
            return true;
        }
        return false;
    }

    std::string parseString() {
        skipWs();
        if (pos >= src.size()) return {};
        const char q = src[pos++];
        std::string out;
        while (pos < src.size()) {
            const char ch = src[pos++];
            if (ch == '\\' && pos < src.size()) {
                const char esc = src[pos++];
                if (esc == 'n') out.push_back('\n');
                else if (esc == 't') out.push_back('\t');
                else if (esc == 'r') out.push_back('\r');
                else out.push_back(esc);
                continue;
            }
            if (ch == q) break;
            out.push_back(ch);
        }
        return out;
    }

    std::string parseIdent() {
        skipWs();
        size_t start = pos;
        while (pos < src.size()) {
            const unsigned char ch = static_cast<unsigned char>(src[pos]);
            if (std::isalnum(ch) || ch == '_' || ch == '.') ++pos;
            else break;
        }
        return src.substr(start, pos - start);
    }

    double parseNumber() {
        skipWs();
        const char* start = src.c_str() + pos;
        char* end = nullptr;
        const double v = std::strtod(start, &end);
        if (end && end != start) {
            pos = static_cast<size_t>(end - src.c_str());
            return v;
        }
        return 0.0;
    }

    PyVal parseExpr() { return parseAddSub(); }

    PyVal parseAddSub() {
        PyVal lhs = parseMulDiv();
        for (;;) {
            const char c = peek();
            if (c != '+' && c != '-') break;
            ++pos;
            PyVal rhs = parseMulDiv();
            if (auto a = lhs.asNum(), b = rhs.asNum(); a && b) {
                lhs.kind = PyVal::kNum;
                lhs.num = (c == '+') ? (*a + *b) : (*a - *b);
            }
        }
        return lhs;
    }

    PyVal parseMulDiv() {
        PyVal lhs = parseUnary();
        for (;;) {
            const char c = peek();
            if (c != '*' && c != '/') break;
            ++pos;
            PyVal rhs = parseUnary();
            if (auto a = lhs.asNum(), b = rhs.asNum(); a && b) {
                lhs.kind = PyVal::kNum;
                lhs.num = (c == '*') ? (*a * *b) : ((*b != 0.0) ? (*a / *b) : 0.0);
            }
        }
        return lhs;
    }

    PyVal parseUnary() {
        const char c = peek();
        if (c == '+' || c == '-') {
            ++pos;
            PyVal inner = parseUnary();
            if (auto a = inner.asNum()) {
                inner.kind = PyVal::kNum;
                inner.num = (c == '-') ? -*a : *a;
            }
            return inner;
        }
        return parsePrimary();
    }

    PyVal parsePrimary() {
        const char c = peek();
        if (c == '\'' || c == '"') {
            PyVal v;
            v.kind = PyVal::kStr;
            v.str = parseString();
            return v;
        }
        if (c == '(') {
            ++pos;
            if (match(')')) {
                PyVal v;
                v.kind = PyVal::kSeq;
                return v;
            }
            PyVal first = parseExpr();
            if (match(',')) {
                PyVal tup;
                tup.kind = PyVal::kSeq;
                tup.seq.push_back(std::move(first));
                while (peek() != ')' && peek() != '\0') {
                    tup.seq.push_back(parseExpr());
                    if (!match(',')) break;
                }
                match(')');
                return tup;
            }
            match(')');
            return first;
        }
        if (c == '[') {
            ++pos;
            PyVal lst;
            lst.kind = PyVal::kSeq;
            while (peek() != ']' && peek() != '\0') {
                lst.seq.push_back(parseExpr());
                if (!match(',')) break;
            }
            match(']');
            return lst;
        }
        if (c == '{') {
            ++pos;
            PyVal dict;
            dict.kind = PyVal::kDict;
            while (peek() != '}' && peek() != '\0') {
                PyVal k = parseExpr();
                match(':');
                PyVal v = parseExpr();
                std::string ks = k.str;
                bool updated = false;
                for (auto& kv : dict.dict) {
                    if (kv.first == ks) {
                        kv.second = std::move(v);
                        updated = true;
                        break;
                    }
                }
                if (!updated) dict.dict.emplace_back(std::move(ks), std::move(v));
                if (!match(',')) break;
            }
            match('}');
            return dict;
        }
        if (std::isdigit(static_cast<unsigned char>(c)) || c == '.') {
            PyVal v;
            v.kind = PyVal::kNum;
            v.num = parseNumber();
            return v;
        }
        const std::string id = parseIdent();
        if (id == "True") {
            PyVal v;
            v.kind = PyVal::kBool;
            v.bval = true;
            return v;
        }
        if (id == "False") {
            PyVal v;
            v.kind = PyVal::kBool;
            v.bval = false;
            return v;
        }
        if (id == "math.pi" || id == "pi") {
            PyVal v;
            v.kind = PyVal::kNum;
            v.num = kPi;
            return v;
        }
        if (id == "None") {
            return PyVal{};
        }
        return PyVal{};
    }
};

std::vector<std::string> parseStringListExpr(const std::string& rhs) {
    PyParser p{rhs, 0};
    PyVal v = p.parseExpr();
    std::vector<std::string> out;
    if (v.kind == PyVal::kStr) {
        pushUniqueLow(out, v.str);
    } else if (v.kind == PyVal::kSeq) {
        for (const PyVal& item : v.seq) {
            if (item.kind == PyVal::kStr) pushUniqueLow(out, item.str);
        }
    }
    return out;
}

std::string stripClassPrefix(const std::string& base) {
    std::string b = trimStr(base);
    const size_t dot = b.rfind('.');
    if (dot != std::string::npos) b = b.substr(dot + 1);
    return trimStr(b);
}

std::string extractDefBody(const std::string& classBody, const std::string& methodName) {
    std::istringstream in(classBody);
    std::string line;
    bool found = false;
    int defIndent = 0;
    std::string out;
    const std::regex defRe("^([ \\t]*)def\\s+" + methodName + "\\s*\\(");
    while (std::getline(in, line)) {
        std::smatch m;
        if (!found) {
            if (std::regex_search(line, m, defRe)) {
                found = true;
                defIndent = static_cast<int>(m[1].length());
            }
            continue;
        }
        size_t nonWs = line.find_first_not_of(" \t");
        if (nonWs == std::string::npos) {
            out.push_back('\n');
            continue;
        }
        if (static_cast<int>(nonWs) <= defIndent) break;
        out += line;
        out.push_back('\n');
    }
    return out;
}

}  // namespace

void AiData::loadTeams(const std::string& tsvPath) {
    teams_.clear();
    for (const auto& c : readTsv(tsvPath)) {
        if (c.size() < 4) continue;
        teams_.push_back({std::atoi(c[0].c_str()), c[1], c[2], c[3]});
    }
}

bool AiData::loadTeamsTxt(const std::string& txtPath) {
    std::ifstream f(txtPath);
    if (!f) return false;
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        lines.push_back(std::move(line));
    }
    std::vector<TeamInfo> parsed;
    for (size_t i = 0; i < lines.size(); ++i) {
        const std::string t = trimStr(lines[i]);
        if (t.size() < 6 || lowStr(t.substr(0, 6)) != "index ") continue;
        TeamInfo ti;
        ti.index = std::atoi(t.c_str() + 6);
        auto nextNonEmpty = [&](size_t& cur) -> std::string {
            while (++cur < lines.size()) {
                std::string s = trimStr(lines[cur]);
                if (!s.empty()) return s;
            }
            return {};
        };
        ti.name = nextNonEmpty(i);
        ti.catchphrase = nextNonEmpty(i);
        if (ti.catchphrase.size() >= 2 && ti.catchphrase.front() == '"' && ti.catchphrase.back() == '"')
            ti.catchphrase = ti.catchphrase.substr(1, ti.catchphrase.size() - 2);
        ti.logo = nextNonEmpty(i);
        std::replace(ti.logo.begin(), ti.logo.end(), '\\', '/');
        if (!ti.name.empty()) parsed.push_back(std::move(ti));
    }
    if (parsed.empty()) return false;
    teams_ = std::move(parsed);
    return true;
}

void AiData::loadBindings(const std::string& tsvPath) {
    bindings_.clear();
    for (const auto& c : readTsv(tsvPath)) {
        if (c.size() < 12) continue;
        BotBinding b;
        b.team = std::atoi(c[0].c_str());
        b.bot = std::atoi(c[1].c_str());
        b.name = c[2];
        b.ai = c[3];
        b.nose = static_cast<float>(std::atof(c[4].c_str()));
        b.invertible = c[5] == "1";
        b.radius = optFloat(c, 6);
        b.topSpeed = optFloat(c, 7);
        b.throttle = optFloat(c, 8);
        b.turn = optFloat(c, 9);
        b.turnSpeed = optFloat(c, 10);
        b.range = optFloat(c, 11);
        if (c.size() > 12) {
            std::stringstream ws(c[12]);
            for (std::string w; std::getline(ws, w, ',');) b.weapons.push_back(std::atoi(w.c_str()));
        }
        if (c.size() > 13) {
            std::stringstream es(c[13]);
            for (std::string kv; std::getline(es, kv, ';');) {
                size_t eq = kv.find('=');
                if (eq != std::string::npos) {
                    const std::string k = kv.substr(0, eq);
                    const std::string v = kv.substr(eq + 1);
                    b.extra[k] = v;
                    if (k == "trigger") b.trigger = v;
                    else if (k == "zone") b.zone = v;
                    else if (k == "whip") b.whip = v;
                    else if (k == "reload") b.reload = std::atoi(v.c_str());
                    else if (k == "triggers") b.triggers = parseStringListExpr(v);
                }
            }
            if (auto it = b.extra.find("car"); it != b.extra.end())
                b.car = (it->second == "True" || it->second == "1" || lowStr(it->second) == "true");
        }
        bindings_[{b.team, b.bot}] = std::move(b);
    }
}

const TeamInfo* AiData::team(int index) const {
    for (const TeamInfo& t : teams_) if (t.index == index) return &t;
    return nullptr;
}

const BotBinding* AiData::binding(int team, int bot) const {
    auto it = bindings_.find({team, bot});
    return it == bindings_.end() ? nullptr : &it->second;
}

bool AiData::parseBotPath(const std::string& botPath, int& team, int& bot) {
    static const std::regex re(R"(Team(\d+)[\\/]+Bot(\d+)\.bot$)", std::regex::icase);
    std::smatch m;
    if (!std::regex_search(botPath, m, re)) return false;
    team = std::atoi(m[1].str().c_str());
    bot = std::atoi(m[2].str().c_str());
    return true;
}

const BotBinding* AiData::bindingForPath(const std::string& botPath) const {
    int t, b;
    return parseBotPath(botPath, t, b) ? binding(t, b) : nullptr;
}

const BotBinding* AiData::bindingForName(const std::string& botName) const {
    if (botName.empty() || bindingsByName_.empty()) return nullptr;
    auto it = bindingsByName_.find(lowStr(trimStr(botName)));
    return it == bindingsByName_.end() ? nullptr : &it->second;
}

const BotBinding* AiData::bindingFor(const std::string& botPath, const std::string& botName) const {
    if (!bindingsByName_.empty()) return bindingForName(botName);
    return bindingForPath(botPath);
}

bool AiData::loadBindingsPy(const std::string& pyPath) {
    bindingsByName_.clear();
    invertibleByName_.clear();
    carByName_.clear();
    std::ifstream f(pyPath);
    if (!f) return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    const std::string src = stripPyCommentsPreserveNewlines(ss.str(), false);

    size_t pos = 0;
    while ((pos = src.find("list.append", pos)) != std::string::npos) {
        size_t lp = src.find('(', pos);
        if (lp == std::string::npos) break;
        int depth = 0;
        char q = 0;
        size_t end = lp;
        for (; end < src.size(); ++end) {
            const char ch = src[end];
            if (q) {
                if (ch == '\\' && end + 1 < src.size()) {
                    ++end;
                    continue;
                }
                if (ch == q) q = 0;
            } else {
                if (ch == '\'' || ch == '"') q = ch;
                else if (ch == '(') ++depth;
                else if (ch == ')') {
                    if (--depth == 0) break;
                }
            }
        }
        if (end >= src.size()) break;
        const std::string entry = src.substr(lp + 1, end - lp - 1);
        pos = end + 1;

        PyParser parser{entry, 0};
        PyVal outer = parser.parseExpr();
        if (outer.kind != PyVal::kSeq || outer.seq.size() < 2) continue;
        if (outer.seq[0].kind != PyVal::kStr || outer.seq[1].kind != PyVal::kStr) continue;

        BotBinding b;
        b.name = outer.seq[0].str;
        b.ai = outer.seq[1].str;

        if (outer.seq.size() >= 3 && outer.seq[2].kind == PyVal::kDict) {
            for (const auto& kv : outer.seq[2].dict) {
                const std::string lk = lowStr(kv.first);
                const PyVal& val = kv.second;
                if (lk == "nose") {
                    if (auto n = val.asNum()) b.nose = static_cast<float>(*n);
                } else if (lk == "invertible") {
                    b.invertible = val.asBool();
                } else if (lk == "car") {
                    b.car = val.asBool();
                    b.extra["car"] = b.car ? "True" : "False";
                } else if (lk == "radius") {
                    if (auto n = val.asNum()) b.radius = static_cast<float>(*n);
                } else if (lk == "topspeed") {
                    if (auto n = val.asNum()) b.topSpeed = static_cast<float>(*n);
                } else if (lk == "throttle") {
                    if (auto n = val.asNum()) b.throttle = static_cast<float>(*n);
                } else if (lk == "turn") {
                    if (auto n = val.asNum()) b.turn = static_cast<float>(*n);
                } else if (lk == "turnspeed") {
                    if (auto n = val.asNum()) b.turnSpeed = static_cast<float>(*n);
                } else if (lk == "range") {
                    if (auto n = val.asNum()) b.range = static_cast<float>(*n);
                } else if (lk == "fbs_range") {
                    if (auto n = val.asNum()) b.fbsRange = static_cast<float>(*n);
                    b.extra["fbs_range"] = val.summaryStr();
                } else if (lk == "clockwise") {
                    b.clockwise = val.asBool();
                    b.extra["clockwise"] = *b.clockwise ? "True" : "False";
                } else if (lk == "chase_time") {
                    if (auto n = val.asNum()) b.chaseTime = static_cast<float>(*n);
                    b.extra["chase_time"] = val.summaryStr();
                } else if (lk == "servorange") {
                    if (auto n = val.asNum()) b.servoRange = static_cast<float>(*n);
                    b.extra["servorange"] = val.summaryStr();
                } else if (lk == "delta") {
                    if (auto n = val.asNum()) b.turretDelta = static_cast<float>(*n);
                    b.extra["delta"] = val.summaryStr();
                } else if (lk == "servonose") {
                    if (auto n = val.asNum()) b.servoNose = static_cast<float>(*n);
                    b.extra["servonose"] = val.summaryStr();
                } else if (lk == "mayfire") {
                    b.mayFire = val.asBool();
                    b.extra["mayfire"] = *b.mayFire ? "True" : "False";
                } else if (lk == "reload") {
                    if (auto n = val.asNum()) b.reload = static_cast<int>(std::llround(*n));
                    b.extra["reload"] = val.summaryStr();
                } else if (lk == "motorid") {
                    if (auto n = val.asNum()) b.motorId = static_cast<int>(std::llround(*n));
                    b.extra["MotorID"] = val.summaryStr();
                } else if (lk == "startangle") {
                    if (auto n = val.asNum()) b.startAngle = static_cast<float>(*n);
                    b.extra["StartAngle"] = val.summaryStr();
                } else if (lk == "tolerance") {
                    if (auto n = val.asNum()) b.tolerance = static_cast<float>(*n);
                    b.extra["Tolerance"] = val.summaryStr();
                } else if (lk == "beta") {
                    if (auto n = val.asNum()) b.betaForce = static_cast<float>(*n);
                    b.extra["beta"] = val.summaryStr();
                } else if (lk == "tactic") {
                    b.tactic = val.str;
                    b.extra["tactic"] = val.str;
                } else if (lk == "trigger") {
                    b.trigger = val.str;
                    b.extra["trigger"] = val.str;
                } else if (lk == "zone") {
                    b.zone = val.str;
                    b.extra["zone"] = val.str;
                } else if (lk == "whip") {
                    b.whip = val.str;
                    b.extra["whip"] = val.str;
                } else if (lk == "triggers") {
                    b.triggers.clear();
                    if (val.kind == PyVal::kStr) b.triggers.push_back(val.str);
                    else if (val.kind == PyVal::kSeq) {
                        for (const auto& item : val.seq) {
                            if (item.kind == PyVal::kStr) b.triggers.push_back(item.str);
                        }
                    }
                    b.extra["triggers"] = val.summaryStr();
                } else if (lk == "weapons") {
                    b.weapons.clear();
                    if (val.kind == PyVal::kSeq) {
                        for (const auto& item : val.seq) {
                            if (auto n = item.asNum()) b.weapons.push_back(static_cast<int>(std::llround(*n)));
                        }
                    } else if (auto n = val.asNum()) {
                        b.weapons.push_back(static_cast<int>(std::llround(*n)));
                    }
                } else {
                    b.extra[kv.first] = val.summaryStr();
                }
            }
        }

        const std::string key = lowStr(trimStr(b.name));
        if (key.empty()) continue;
        invertibleByName_[key] = b.invertible;
        carByName_[key] = b.car;
        bindingsByName_[key] = std::move(b);
    }
    return !bindingsByName_.empty();
}

void AiData::seedBuiltinProfiles() {
    profiles_.clear();
    auto reg = [&](AiClassProfile p) {
        const std::string k = lowStr(p.name);
        profiles_[k] = std::move(p);
    };
    {
        AiClassProfile p;
        p.name = "Rammer";
        p.baseClass = "SuperAI";
        p.useCharge = true;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Pusher";
        p.baseClass = "SuperAI";
        p.useCharge = true;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "PusherPiston";
        p.baseClass = "SuperAI";
        p.useCharge = true;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Flipper";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.isFlipper = true;
        p.zoneRules.push_back({"flip", {"flip", "fire"}, 0});
        p.srimechTriggers = {"flip", "fire"};
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Chopper";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.useReorient = true;
        p.zoneRules.push_back({"weapon", {"fire"}, 0});
        p.srimechTriggers = {"fire"};
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Poker";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.isPoker = true;
        p.defaultReloadTicks = 4;
        p.zoneRules.push_back({"weapon", {"fire"}, 4});
        p.srimechTriggers = {"fire"};
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Spinner";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.isSpinner = true;
        p.spinTrigger = "spin";
        p.defaultSpinRange = 3.0f;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "DirectionalSpinner";
        p.baseClass = "Spinner";
        p.useEngage = true;
        p.isSpinner = true;
        p.isDirectionalSpinner = true;
        p.spinTrigger = "spin";
        p.defaultSpinRange = 3.0f;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "Whipper";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.isWhipper = true;
        p.whipZone = "whipzone";
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "NoBrain";
        p.baseClass = "SuperAI";
        p.isNoBrain = true;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "SimpleWeapon";
        p.baseClass = "SuperAI";
        p.isNoBrain = true;
        reg(p);
    }
    {
        AiClassProfile p;
        p.name = "LittleMetalFriend";
        p.baseClass = "SuperAI";
        p.useEngage = true;
        p.isGrabber = true;
        p.grabZone = "squeeze";
        p.grabChannels = {"lefthook", "righthook"};
        p.grabOpenVal = 1.0f;
        p.grabCloseVal = -1.0f;
        p.isSpinner = true;
        p.spinTrigger = "spin";
        p.defaultSpinRange = 3.0f;
        p.srimechTriggers = {"srimech"};
        reg(p);
    }
    builtinProfileNames_.clear();
    for (const auto& [k, _] : profiles_) builtinProfileNames_.insert(k);
    builtinProfilesSeeded_ = true;
}

size_t AiData::loadAiScripts(const std::string& aiDir) {
    seedBuiltinProfiles();
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists(aiDir, ec) || !fs::is_directory(aiDir, ec)) return profiles_.size();

    static const std::regex classRe(R"(^class\s+([A-Za-z_]\w*)\s*\(([^)]*)\)\s*:)");
    static const std::regex nameAssignRe(R"(^\s*name\s*=\s*['"]([^'"]+)['"])");
    static const std::regex zoneAttrRe(R"(\bself\.(zone\d*)\s*=\s*['"]([^'"]+)['"])");
    static const std::regex trigAttrRe(R"(\bself\.(triggers?\d*)\s*=\s*(\[[^\r\n]*\]|\([^\r\n]*\)|['"][^'"]*['"]))");
    static const std::regex reloadRe(R"(\bself\.reloadDelay\s*=\s*(\d+))");
    static const std::regex spinRangeRe(R"(\bself\.spin_range\s*=\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+))");
    static const std::regex trigStrRe(R"(\bself\.trigger\s*=\s*['"]([^'"]+)['"])");
    static const std::regex spinspeedRe(R"(\bself\.spinspeed\s*=)");
    static const std::regex inputLitRe(R"(\bself\.Input\s*\(\s*['"]([^'"]+)['"]\s*,)");
    static const std::regex inputSelfAttrRe(R"(\bself\.Input\s*\(\s*self\.(trigger\d*)\s*,)");
    static const std::regex forSelfAttrRe(R"(\bfor\s+\w+\s+in\s+self\.(triggers?\d*)\s*:)");
    static const std::regex turnRangeRe(R"(\bself\.turn_range\s*=\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+))");
    static const std::regex servoRangeRe(R"(\bself\.servo_range\s*=\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+))");
    static const std::regex deltaRe(R"(\bself\.delta\s*=\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+))");
    static const std::regex servoNoseRe(R"(\bself\.servoNose\s*=\s*(-?[0-9]+(?:\.[0-9]*)?|-?\.[0-9]+))");
    static const std::regex funcAliasRe(R"(\bself\.\w+Function\s*=\s*self\.(\w+))");
    static const std::regex inputOnRe(R"(\bself\.Input\s*\(\s*['"]([^'"]+)['"]\s*,\s*0\s*,\s*(?:100|1)\s*\))");
    static const std::regex spinRevRe(R"(\bself\.Input\s*\(\s*['"][Ss]pin['"]\s*,\s*0\s*,\s*-100\s*\))");
    static const std::regex selfTrigAttrRe(R"(\bself\.(triggers?\d*)\b)");

    std::vector<fs::path> pyFiles;
    for (const auto& ent : fs::directory_iterator(aiDir, ec)) {
        if (!ent.is_regular_file(ec)) continue;
        const std::string fn = lowStr(ent.path().filename().string());
        if (ent.path().extension() != ".py" && ent.path().extension() != ".PY") continue;
        if (fn == "bindings.py" || fn == "special bindings.py" || fn == "tactics.py" ||
            fn == "__init__.py" || fn == "export.py")
            continue;
        pyFiles.push_back(ent.path());
    }
    std::sort(pyFiles.begin(), pyFiles.end());

    for (const fs::path& p : pyFiles) {
        std::ifstream f(p);
        if (!f) continue;
        std::ostringstream ss;
        ss << f.rdbuf();
        const std::string clean = stripPyCommentsPreserveNewlines(ss.str(), true);

        // Split into per-class slices along top-level `class Name(Base):`.
        struct ClassSlice {
            std::string name;
            std::string base;
            std::string body;
        };
        std::vector<ClassSlice> slices;
        std::istringstream lineIn(clean);
        std::string line;
        while (std::getline(lineIn, line)) {
            std::smatch cm;
            if (std::regex_search(line, cm, classRe)) {
                slices.push_back({cm[1].str(), stripClassPrefix(cm[2].str()), {}});
            } else if (!slices.empty()) {
                slices.back().body += line;
                slices.back().body.push_back('\n');
            }
        }

        for (const ClassSlice& cs : slices) {
            if (lowStr(cs.base) == "tactic") continue;  // skip AI.Tactic helper subclasses (e.g. Bee's Ram tactic)

            const std::string body = cs.body;
            const std::string lbody = lowStr(body);

            // Detect explicit display `name = "..."` inside class body before profile registration
            // (matches RA2's AI.register(), so e.g. Swarf.py with `class TopPusher` + `name = "Swarf"`
            // registers strictly under "swarf" and never clobbers TopPusher.py).
            std::string altName;
            {
                std::istringstream bis(body);
                std::string bl;
                while (std::getline(bis, bl)) {
                    std::smatch nm;
                    if (std::regex_search(bl, nm, nameAssignRe)) {
                        altName = nm[1].str();
                        break;
                    }
                }
            }

            const std::string regName = !altName.empty() ? altName : cs.name;
            const std::string lowReg = lowStr(regName);
            const bool isBuiltin = builtinProfileNames_.count(lowReg) > 0;
            AiClassProfile prof = isBuiltin ? profiles_[lowReg] : AiClassProfile{};
            prof.name = regName;
            prof.baseClass = cs.base;

            const std::string initBody = extractDefBody(body, "__init__");
            const std::string& tacticSrc = initBody.empty() ? body : initBody;
            const std::string actBody = extractDefBody(body, "Activate");
            const std::string chkBody = extractDefBody(body, "CheckSensors");
            const std::string tickBody = extractDefBody(body, "Tick");
            const std::string szeBody = extractDefBody(body, "SmartZoneEvent");
            const std::string invBody = extractDefBody(body, "InvertHandler");

            // Base tactics (scoped to __init__ so LostComponent fallbacks don't bleed into start tactics)
            const bool hasEngage = tacticSrc.find("Tactics.Engage") != std::string::npos ||
                                   tacticSrc.find("FlipperEngage") != std::string::npos ||
                                   tacticSrc.find("theTactic = \"Engage\"") != std::string::npos ||
                                   tacticSrc.find("theTactic = 'Engage'") != std::string::npos;
            if (hasEngage) prof.useEngage = true;
            const bool tacticArgBranch = tacticSrc.find("'tactic' in args") != std::string::npos ||
                                         tacticSrc.find("\"tactic\" in args") != std::string::npos;
            if (!(tacticArgBranch && hasEngage) &&
                (tacticSrc.find("Tactics.Charge") != std::string::npos ||
                 tacticSrc.find("Tactics.Ram") != std::string::npos ||
                 tacticSrc.find("Tactics.Shove") != std::string::npos ||
                 tacticSrc.find("Tactics.ReverseRam") != std::string::npos)) {
                prof.useCharge = true;
            }
            if (tacticSrc.find("Tactics.Reorient") != std::string::npos) prof.useReorient = true;
            if (lowReg == "flipper2" || body.find("FlipperEngage") != std::string::npos) prof.isFlipper = true;

            // Collect zone and trigger attributes defined on self before spinTrigger selection.
            std::map<std::string, std::string> zonesByAttr;
            for (std::sregex_iterator it(body.begin(), body.end(), zoneAttrRe), end; it != end; ++it) {
                zonesByAttr[lowStr((*it)[1].str())] = lowStr((*it)[2].str());
            }
            std::map<std::string, std::vector<std::string>> trigsByAttr;
            for (std::sregex_iterator it(body.begin(), body.end(), trigAttrRe), end; it != end; ++it) {
                const std::string attr = lowStr((*it)[1].str());
                auto vals = parseStringListExpr((*it)[2].str());
                if (!vals.empty()) trigsByAttr[attr] = std::move(vals);
            }

            // FBS / spin speed / spin range / spin trigger
            if (lowReg == "fbs" || lowReg.rfind("fbs_", 0) == 0 || lowStr(cs.base) == "fbs" ||
                std::regex_search(body, spinspeedRe) ||
                body.find("fbs_range") != std::string::npos ||
                body.find("ThwackLeft") != std::string::npos) {
                prof.isFbs = true;
                prof.isSpinner = true;
            }
            {
                std::smatch sm;
                if (std::regex_search(tacticSrc, sm, turnRangeRe) || std::regex_search(body, sm, turnRangeRe)) {
                    prof.defaultFbsRange = static_cast<float>(std::atof(sm[1].str().c_str()));
                }
                if (std::regex_search(body, sm, spinRangeRe)) {
                    prof.isSpinner = true;
                    prof.defaultSpinRange = static_cast<float>(std::atof(sm[1].str().c_str()));
                }
                if (prof.isSpinner && zonesByAttr.find("zone") == zonesByAttr.end() &&
                    std::regex_search(body, sm, trigStrRe)) {
                    prof.spinTrigger = lowStr(sm[1].str());
                }
                if (std::regex_search(body, sm, reloadRe)) {
                    prof.defaultReloadTicks = std::atoi(sm[1].str().c_str());
                }
            }

            // Judge-style servo/thruster hammer AI detection
            if (lowReg == "judge" ||
                (body.find("GetMotorAngle") != std::string::npos && lbody.find("\"hammer\"") != std::string::npos)) {
                prof.isJudge = true;
                prof.hammerChannel = "hammer";
                if (prof.defaultReloadTicks <= 0) prof.defaultReloadTicks = 4;
                prof.useEngage = true;
                prof.useCharge = false;
            }

            // LaserGuided-style servo turret AI detection
            if (!prof.isJudge && body.find("AimTowards") != std::string::npos &&
                body.find("GetMotorAngle") != std::string::npos &&
                (lbody.find("'servo'") != std::string::npos || lbody.find("\"servo\"") != std::string::npos)) {
                prof.isTurret = true;
                prof.turretServoChannel = "servo";
                prof.turretFireChannel = "servofire";
                prof.turretRequiresZone = (tickBody.find("botinzone") != std::string::npos);
                std::smatch sm;
                if (std::regex_search(tacticSrc, sm, servoRangeRe))
                    prof.defaultServoRange = static_cast<float>(std::atof(sm[1].str().c_str()));
                if (std::regex_search(tacticSrc, sm, deltaRe))
                    prof.defaultTurretDelta = static_cast<float>(std::atof(sm[1].str().c_str()));
                if (std::regex_search(tacticSrc, sm, servoNoseRe))
                    prof.defaultServoNose = static_cast<float>(std::atof(sm[1].str().c_str()));
            }

            // Whipper / Frenzy / Topknot detection
            if (body.find("WhipBackAndForth") != std::string::npos || body.find("WhipAround") != std::string::npos ||
                body.find("self.whipFunction") != std::string::npos) {
                prof.isWhipper = true;
                if (auto zit = zonesByAttr.find("zone"); zit != zonesByAttr.end()) prof.whipZone = zit->second;
                const std::string wbf = extractDefBody(body, "WhipBackAndForth");
                std::smatch im;
                if (std::regex_search(wbf, im, inputLitRe)) {
                    prof.whipChannel = lowStr(im[1].str());
                }
            }

            // LittleMetalFriend-style grabber/crusher detection (analog Lefthook / Righthook)
            if (!tickBody.empty()) {
                static const std::regex hookNegRe(R"(\bself\.Input\s*\(\s*['"](Lefthook|Righthook)['"]\s*,\s*0\s*,\s*-100\s*\))", std::regex::icase);
                static const std::regex hookZeroRe(R"(\bself\.Input\s*\(\s*['"](Lefthook|Righthook)['"]\s*,\s*0\s*,\s*0\s*\))", std::regex::icase);
                static const std::regex hookPosRe(R"(\bself\.Input\s*\(\s*['"](Lefthook|Righthook)['"]\s*,\s*0\s*,\s*100\s*\))", std::regex::icase);
                static const std::regex regZoneLitRe(R"(\bself\.RegisterSmartZone\s*\(\s*['"]([^'"]+)['"]\s*,)");
                std::vector<std::string> foundHooks;
                for (std::sregex_iterator it(tickBody.begin(), tickBody.end(), hookNegRe), end; it != end; ++it) {
                    pushUniqueLow(foundHooks, (*it)[1].str());
                }
                if (!foundHooks.empty()) {
                    prof.isGrabber = true;
                    prof.isWhipper = false;
                    prof.grabChannels = std::move(foundHooks);
                    prof.grabCloseVal = -1.0f;
                    const bool hasZero = std::regex_search(tickBody, hookZeroRe);
                    const bool hasPos = std::regex_search(tickBody, hookPosRe);
                    prof.grabOpenVal = (hasZero && !hasPos) ? 0.0f : 1.0f;
                    std::smatch zm;
                    if (!actBody.empty() && std::regex_search(actBody, zm, regZoneLitRe)) {
                        prof.grabZone = lowStr(zm[1].str());
                    } else if (prof.grabZone.empty()) {
                        prof.grabZone = "squeeze";
                    }
                }
            }

            // Continuous channels enabled once inside Activate() (e.g. EternalFlame, AlcoholicStepfather)
            if (!actBody.empty()) {
                for (std::sregex_iterator it(actBody.begin(), actBody.end(), inputOnRe), end; it != end; ++it) {
                    pushUniqueLow(prof.alwaysOnChannels, (*it)[1].str());
                }
            }

            // Inverted analog spin reversal (e.g. Drum, VertSpinner)
            if (tickBody.find("IsUpsideDown") != std::string::npos && std::regex_search(tickBody, spinRevRe)) {
                prof.invertReverseSpin = true;
            }

            // Collect CheckSensors, Tick, plus helper methods assigned via `self.*Function = self.<Method>` (e.g. Arrowhead::Backup)
            std::vector<std::string> zoneSearchBodies = {chkBody, tickBody};
            for (std::sregex_iterator it(initBody.begin(), initBody.end(), funcAliasRe), end; it != end; ++it) {
                const std::string helperBody = extractDefBody(body, (*it)[1].str());
                if (!helperBody.empty()) zoneSearchBodies.push_back(helperBody);
            }

            // InvertHandler self-righting channels & invert-only trigger attributes
            std::set<std::string> invertOnlyTrigAttrs;
            if (!invBody.empty()) {
                for (std::sregex_iterator it(invBody.begin(), invBody.end(), forSelfAttrRe), end; it != end; ++it) {
                    const std::string attr = lowStr((*it)[1].str());
                    if (auto tit = trigsByAttr.find(attr); tit != trigsByAttr.end()) {
                        for (const std::string& c : tit->second) pushUniqueLow(prof.srimechTriggers, c);
                    }
                }
                for (std::sregex_iterator it(invBody.begin(), invBody.end(), inputSelfAttrRe), end; it != end; ++it) {
                    const std::string attr = lowStr((*it)[1].str());
                    if (auto tit = trigsByAttr.find(attr); tit != trigsByAttr.end()) {
                        for (const std::string& c : tit->second) pushUniqueLow(prof.srimechTriggers, c);
                    }
                }
                for (std::sregex_iterator it(invBody.begin(), invBody.end(), inputLitRe), end; it != end; ++it) {
                    pushUniqueLow(prof.srimechTriggers, (*it)[1].str());
                }
                // Identify self.triggersN / self.triggerN used exclusively inside InvertHandler (e.g. Arrowhead.triggers2)
                std::set<std::string> usedOutside;
                auto collectAttrs = [&](const std::string& blk) {
                    for (std::sregex_iterator it(blk.begin(), blk.end(), selfTrigAttrRe), end; it != end; ++it) {
                        usedOutside.insert(lowStr((*it)[1].str()));
                    }
                };
                for (const std::string& blk : zoneSearchBodies) collectAttrs(blk);
                collectAttrs(szeBody);
                for (std::sregex_iterator it(invBody.begin(), invBody.end(), selfTrigAttrRe), end; it != end; ++it) {
                    const std::string attr = lowStr((*it)[1].str());
                    if (usedOutside.count(attr) != 0) continue;
                    // Only exclude invert-only trigger attributes that carry self-righting channels (e.g. Arrowhead.triggers2 = ["Srimech"]),
                    // never weapon triggers reused in InvertHandler (e.g. Flipper2.trigger = "Flip").
                    auto tit = trigsByAttr.find(attr);
                    if (tit != trigsByAttr.end() && !tit->second.empty()) {
                        bool allSrimech = true;
                        for (const std::string& v : tit->second) {
                            if (v != "srimech") { allSrimech = false; break; }
                        }
                        if (allSrimech) invertOnlyTrigAttrs.insert(attr);
                    }
                }
            }

            // Extra Tick() self-righting channels guarded by `IsUpsideDown()` (e.g. VertSpinner Sriturn, SpinupOmni2 Sridrive, InvertOmni DriveBack)
            if (!tickBody.empty()) {
                size_t upPos = 0;
                const std::string needle = "IsUpsideDown(";
                while ((upPos = tickBody.find(needle, upPos)) != std::string::npos) {
                    const size_t preStart = upPos >= 12 ? upPos - 12 : 0;
                    const std::string pre = tickBody.substr(preStart, upPos - preStart);
                    if (pre.find("not ") == std::string::npos) {
                        const std::string sub = tickBody.substr(upPos, std::min<size_t>(220, tickBody.size() - upPos));
                        for (std::sregex_iterator it(sub.begin(), sub.end(), inputOnRe), end; it != end; ++it) {
                            const std::string ch = lowStr((*it)[1].str());
                            if (ch != "spin" && ch != "forward" && ch != "leftright") {
                                pushUniqueLow(prof.srimechTriggers, ch);
                            }
                        }
                    }
                    upPos += needle.size();
                }
            }

            // CheckSensors / Tick / helper methods literal zone-input wiring (Dual, EcoOmni, TopPusher, Arrowhead, etc.)
            auto findZoneTriggeredInput = [&](const std::string& attrSuffix) -> std::string {
                // Dual.py pattern: CheckSensors reads GetZoneContents(self.zone1) then calls self.Input("Fire2", 0, 1)
                const std::string needle = "self.zone" + attrSuffix;
                for (const std::string& blk : zoneSearchBodies) {
                    const size_t zp = blk.find(needle);
                    if (zp != std::string::npos) {
                        const std::string sub = blk.substr(zp, std::min<size_t>(600, blk.size() - zp));
                        std::smatch im;
                        if (std::regex_search(sub, im, inputLitRe)) return lowStr(im[1].str());
                    }
                }
                auto searchZoneFlag = [&](const std::string& bn) -> std::string {
                    for (const std::string& blk : zoneSearchBodies) {
                        size_t bp = 0;
                        while ((bp = blk.find(bn, bp)) != std::string::npos) {
                            const size_t after = bp + bn.size();
                            if (after < blk.size() && std::isdigit(static_cast<unsigned char>(blk[after]))) {
                                bp = after;
                                continue;
                            }
                            const std::string sub = blk.substr(bp, std::min<size_t>(300, blk.size() - bp));
                            std::smatch im;
                            if (std::regex_search(sub, im, inputLitRe)) return lowStr(im[1].str());
                            bp = after;
                        }
                    }
                    return {};
                };
                if (!attrSuffix.empty()) {
                    // EcoOmni.py / Arrowhead.py pattern: self.botinzoneN == 1 ... self.Input("Fire2", 0, 1)
                    if (std::string r = searchZoneFlag("botinzone" + attrSuffix); !r.empty()) return r;
                    if (std::string r = searchZoneFlag("compinzone" + attrSuffix); !r.empty()) return r;
                    // Flipper2.py pattern: SmartZoneEvent `if id == 2:` sets `self.botinzone` (no "2" suffix).
                    if (attrSuffix == "2") {
                        const size_t id2Pos = szeBody.find("id == 2");
                        if (id2Pos != std::string::npos) {
                            const std::string id2Sub = szeBody.substr(id2Pos, std::min<size_t>(300, szeBody.size() - id2Pos));
                            if (id2Sub.find("botinzone") != std::string::npos &&
                                id2Sub.find("botinzone2") == std::string::npos) {
                                if (std::string r = searchZoneFlag("botinzone"); !r.empty()) return r;
                            }
                        }
                    }
                } else {
                    // TopPusher.py pattern: self.compinzone == 1 ... self.Input("Push", 0, 100)
                    if (std::string r = searchZoneFlag("compinzone"); !r.empty()) return r;
                    if (std::string r = searchZoneFlag("botinzone"); !r.empty()) return r;
                }
                return {};
            };

            // Build declarative zone -> triggers rules
            std::vector<AiZoneRule> extractedRules;
            for (const auto& [zAttr, zName] : zonesByAttr) {
                const std::string suffix = zAttr.size() > 4 ? zAttr.substr(4) : "";  // "" or "1", "2", ...
                const std::string trigsKey = "triggers" + suffix;
                const std::string trigKey = "trigger" + suffix;
                std::vector<std::string> chs;
                if (auto tit = trigsByAttr.find(trigsKey);
                    tit != trigsByAttr.end() && invertOnlyTrigAttrs.count(trigsKey) == 0) {
                    chs = tit->second;
                } else if (auto tit2 = trigsByAttr.find(trigKey);
                           tit2 != trigsByAttr.end() && invertOnlyTrigAttrs.count(trigKey) == 0) {
                    chs = tit2->second;
                } else {
                    const std::string inferred = findZoneTriggeredInput(suffix);
                    if (!inferred.empty()) chs.push_back(inferred);
                }
                if (chs.empty()) continue;
                // Do not treat EcoOmni's spin-enable zone ("spin") as a firing weapon zone unless explicitly triggered by fire/triggers
                if (zName == "spin" && chs.size() == 1 && chs[0] == "spin") continue;
                extractedRules.push_back({zName, std::move(chs), prof.defaultReloadTicks});
            }
            if (!prof.isGrabber && !actBody.empty() && !szeBody.empty()) {
                static const std::regex regZoneIdRe(R"(\bself\.RegisterSmartZone\s*\(\s*['"]([^'"]+)['"]\s*,\s*(\d+)\s*\))");
                static const std::regex szeBranchRe(R"(\b(?:elif|if)\s+id\s*==\s*(\d+)\b)");
                static const std::regex szeEndRe(R"(\b(?:elif|if)\s+id\s*==|\belse\s*:)");
                for (std::sregex_iterator it(actBody.begin(), actBody.end(), regZoneIdRe), end; it != end; ++it) {
                    const std::string zName = lowStr((*it)[1].str());
                    const std::string idStr = (*it)[2].str();
                    bool exists = false;
                    for (const auto& er : extractedRules) {
                        if (er.zone == zName) { exists = true; break; }
                    }
                    if (exists) continue;
                    size_t branchPos = std::string::npos;
                    size_t branchEnd = szeBody.size();
                    for (std::sregex_iterator bit(szeBody.begin(), szeBody.end(), szeBranchRe), bend; bit != bend; ++bit) {
                        if ((*bit)[1].str() == idStr) {
                            const size_t after = static_cast<size_t>((*bit).position() + (*bit).length());
                            if (after < szeBody.size() && std::isdigit(static_cast<unsigned char>(szeBody[after]))) continue;
                            branchPos = after;
                            std::smatch em;
                            const std::string tail = szeBody.substr(branchPos);
                            if (std::regex_search(tail, em, szeEndRe)) {
                                branchEnd = branchPos + static_cast<size_t>(em.position());
                            }
                            break;
                        }
                    }
                    if (branchPos == std::string::npos) continue;
                    const std::string slice = szeBody.substr(branchPos, branchEnd - branchPos);
                    std::vector<std::string> chs;
                    for (std::sregex_iterator iit(slice.begin(), slice.end(), inputOnRe), iend; iit != iend; ++iit) {
                        const std::string ch = lowStr((*iit)[1].str());
                        if (ch != "spin" && ch != "forward" && ch != "leftright") {
                            pushUniqueLow(chs, ch);
                        }
                    }
                    if (!chs.empty()) {
                        extractedRules.push_back({zName, std::move(chs), 0});
                    }
                }
            }
            if (!extractedRules.empty()) {
                if (isBuiltin && !prof.zoneRules.empty()) {
                    // Preserve curated builtin rules (e.g. Flipper/Chopper/Poker) while allowing reload updates.
                } else {
                    prof.zoneRules = std::move(extractedRules);
                }
            }

            profiles_[lowReg] = prof;
        }
    }

    // Inheritance pass (cycle-safe, depth <= 8): subclasses inherit unset base properties.
    for (int iter = 0; iter < 8; ++iter) {
        bool changed = false;
        for (auto& [k, prof] : profiles_) {
            if (prof.baseClass.empty()) continue;
            const std::string lb = lowStr(prof.baseClass);
            if (lb == "superai" || lb == k) continue;
            auto bit = profiles_.find(lb);
            if (bit == profiles_.end()) continue;
            const AiClassProfile& base = bit->second;

            auto setOr = [&](bool& dst, bool src) {
                if (!dst && src) { dst = true; changed = true; }
            };
            setOr(prof.isNoBrain, base.isNoBrain);
            setOr(prof.useEngage, base.useEngage);
            setOr(prof.useCharge, base.useCharge);
            setOr(prof.useReorient, base.useReorient);
            setOr(prof.isSpinner, base.isSpinner);
            setOr(prof.isDirectionalSpinner, base.isDirectionalSpinner);
            setOr(prof.isWhipper, base.isWhipper);
            setOr(prof.isGrabber, base.isGrabber);
            if (prof.isGrabber && base.isGrabber) {
                if (prof.grabZone.empty() && !base.grabZone.empty()) {
                    prof.grabZone = base.grabZone;
                    changed = true;
                }
                if (prof.grabChannels.empty() && !base.grabChannels.empty()) {
                    prof.grabOpenVal = base.grabOpenVal;
                    prof.grabCloseVal = base.grabCloseVal;
                    changed = true;
                }
                for (const std::string& ch : base.grabChannels) {
                    const size_t before = prof.grabChannels.size();
                    pushUniqueLow(prof.grabChannels, ch);
                    if (prof.grabChannels.size() != before) changed = true;
                }
            }
            setOr(prof.isFlipper, base.isFlipper);
            setOr(prof.isPoker, base.isPoker);
            setOr(prof.isFbs, base.isFbs);
            setOr(prof.isJudge, base.isJudge);
            setOr(prof.isTurret, base.isTurret);
            setOr(prof.turretRequiresZone, base.turretRequiresZone);
            setOr(prof.invertReverseSpin, base.invertReverseSpin);

            if (prof.hammerChannel.empty() && !base.hammerChannel.empty()) {
                prof.hammerChannel = base.hammerChannel;
                changed = true;
            }
            if (base.isJudge && !prof.isJudge) {
                prof.defaultMotorId = base.defaultMotorId;
                prof.defaultStartAngle = base.defaultStartAngle;
                prof.defaultTolerance = base.defaultTolerance;
                changed = true;
            }
            if (base.isTurret && !prof.isTurret) {
                prof.turretServoChannel = base.turretServoChannel;
                prof.turretFireChannel = base.turretFireChannel;
                prof.defaultServoRange = base.defaultServoRange;
                prof.defaultTurretDelta = base.defaultTurretDelta;
                prof.defaultServoNose = base.defaultServoNose;
                changed = true;
            }
            if (base.isFbs && !prof.isFbs) {
                prof.defaultFbsRange = base.defaultFbsRange;
                changed = true;
            }

            if (prof.spinTrigger.empty() && !base.spinTrigger.empty()) {
                prof.spinTrigger = base.spinTrigger;
                changed = true;
            }
            if (prof.defaultReloadTicks == 0 && base.defaultReloadTicks != 0) {
                prof.defaultReloadTicks = base.defaultReloadTicks;
                changed = true;
            }
            if (prof.whipZone == "whipzone" && !base.whipZone.empty() && base.whipZone != "whipzone") {
                prof.whipZone = base.whipZone;
                changed = true;
            }
            if (prof.whipChannel.empty() && !base.whipChannel.empty()) {
                prof.whipChannel = base.whipChannel;
                changed = true;
            }
            if (!base.zoneRules.empty()) {
                for (const AiZoneRule& br : base.zoneRules) {
                    bool hasZone = false;
                    for (const AiZoneRule& pr : prof.zoneRules) {
                        if (pr.zone == br.zone) { hasZone = true; break; }
                    }
                    if (!hasZone) {
                        prof.zoneRules.push_back(br);
                        changed = true;
                    }
                }
            }
            for (const std::string& st : base.srimechTriggers) {
                const size_t before = prof.srimechTriggers.size();
                pushUniqueLow(prof.srimechTriggers, st);
                if (prof.srimechTriggers.size() != before) changed = true;
            }
            for (const std::string& ao : base.alwaysOnChannels) {
                const size_t before = prof.alwaysOnChannels.size();
                pushUniqueLow(prof.alwaysOnChannels, ao);
                if (prof.alwaysOnChannels.size() != before) changed = true;
            }
        }
        if (!changed) break;
    }
    return profiles_.size();
}

const AiClassProfile* AiData::profileFor(const std::string& aiClassName) const {
    if (!builtinProfilesSeeded_) {
        const_cast<AiData*>(this)->seedBuiltinProfiles();
    }
    if (aiClassName.empty()) return nullptr;
    auto it = profiles_.find(lowStr(trimStr(aiClassName)));
    return it == profiles_.end() ? nullptr : &it->second;
}

size_t AiData::aiProfileCount() const {
    if (!builtinProfilesSeeded_) {
        const_cast<AiData*>(this)->seedBuiltinProfiles();
    }
    return profiles_.size();
}

bool AiData::isInvertible(const std::string& botPath, const std::string& botName) const {
    if (!botName.empty()) {
        auto it = invertibleByName_.find(lowStr(trimStr(botName)));
        if (it != invertibleByName_.end()) return it->second;
    }
    const BotBinding* b = bindingFor(botPath, botName);
    return b ? b->invertible : false;
}

bool AiData::isCarSteering(const std::string& botPath, const std::string& botName) const {
    if (!botName.empty()) {
        auto it = carByName_.find(lowStr(trimStr(botName)));
        if (it != carByName_.end()) return it->second;
    }
    const BotBinding* b = bindingFor(botPath, botName);
    return b ? b->car : false;
}

}  // namespace ra2
