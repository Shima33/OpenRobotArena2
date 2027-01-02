#include "scene/bot_assembly.hpp"
#include "formats/cfz.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <unordered_map>

namespace ra2 {
namespace {

bool ieq(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
    return true;
}

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trim(std::string_view v) {
    size_t a = 0;
    while (a < v.size() && (v[a] == ' ' || v[a] == '\t' || v[a] == '\r' || v[a] == '\n')) ++a;
    size_t b = v.size();
    while (b > a && (v[b - 1] == ' ' || v[b - 1] == '\t' || v[b - 1] == '\r' || v[b - 1] == '\n')) --b;
    return std::string(v.substr(a, b - a));
}

std::string normalizeComponentKey(std::string rel) {
    std::replace(rel.begin(), rel.end(), '/', '\\');
    rel = lower(trim(rel));
    while (!rel.empty() && rel.front() == '\\') rel.erase(rel.begin());
    if (rel.rfind("components\\", 0) != 0) rel = "components\\" + rel;
    return rel;
}

std::string normalizeCanonicalPath(std::string_view rel) {
    std::string s = trim(rel);
    std::replace(s.begin(), s.end(), '/', '\\');
    while (!s.empty() && s.front() == '\\') s.erase(s.begin());
    const std::string low = lower(s);
    if (low.rfind("components\\", 0) != 0) s = "Components\\" + s;
    return s;
}

std::vector<std::string> splitCommaTrim(const std::string& raw) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= raw.size()) {
        size_t comma = raw.find(',', start);
        if (comma == std::string::npos) comma = raw.size();
        std::string tok = trim(std::string_view(raw).substr(start, comma - start));
        while (!tok.empty() && tok.front() == '"') tok.erase(tok.begin());
        while (!tok.empty() && tok.back() == '"') tok.pop_back();
        tok = trim(tok);
        if (!tok.empty()) out.push_back(std::move(tok));
        if (comma == raw.size()) break;
        start = comma + 1;
    }
    return out;
}

std::string stemFromKey(const std::string& key) {
    size_t slash = key.find_last_of("\\/");
    std::string baseName = slash == std::string::npos ? key : key.substr(slash + 1);
    size_t dot = baseName.find_last_of('.');
    return dot == std::string::npos ? baseName : baseName.substr(0, dot);
}

bool isTopLevelComponentKey(const std::string& key) {
    // Normalized keys begin with "components\\" (11 chars).
    // Retail RA2 populates the Bot Lab palette strictly from top-level Components\*.txt.
    return key.rfind("components\\", 0) == 0 && key.find('\\', 11) == std::string::npos;
}

int componentKeyTier(const std::string& key) {
    if (isTopLevelComponentKey(key)) return 2;
    if (key.rfind("components\\styles\\", 0) == 0 && key.find('\\', 18) == std::string::npos) return 1;
    return 0;
}

std::map<std::string, std::string> parseTxtKv(std::string_view text) {
    std::map<std::string, std::string> kv;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t eol = text.find('\n', pos);
        if (eol == std::string_view::npos) eol = text.size();
        std::string line = trim(text.substr(pos, eol - pos));
        pos = eol + 1;
        if (line.empty() || line[0] == '#') continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        kv[lower(trim(std::string_view(line).substr(0, eq)))] =
            trim(std::string_view(line).substr(eq + 1));
    }
    return kv;
}

void applyCategoryDefaults(int cat, ComponentStats& st) {
    st.category = cat;
    switch (cat) {
        case 1: st.hitpoints = 400.f; st.fracture = 0.f; break;   // power
        case 2: st.hitpoints = 100.f; st.fracture = 15.f; break;  // extenders
        case 3: st.hitpoints = 400.f; st.fracture = 20.f; break;  // mechanics
        case 4: st.hitpoints = 400.f; st.fracture = 20.f; break;  // mobility
        case 5: st.hitpoints = 1000.f; st.fracture = 20.f; break; // weapons
        case 6: st.hitpoints = 1000.f; st.fracture = 60.f; break; // extras
        default: st.category = 3; st.hitpoints = 400.f; st.fracture = 20.f; break;
    }
}

std::string canonicalizeBaseClass(std::string_view raw) {
    const std::string t = trim(raw);
    static constexpr const char* kCanonicalBases[] = {
        "Chassis", "Component", "Weapon", "Wheel", "SpinMotor", "BurstMotor",
        "ServoMotor", "Steering", "Battery", "AirTank", "BurstPiston", "ServoPiston",
        "SmartZone", "ControlBoard", "AxleMount", "Cannon", "Flamethrower",
        "Hovercraft", "Magnet",
    };
    for (const char* canon : kCanonicalBases) {
        if (ieq(t, canon)) return canon;
    }
    return t;
}

void initCombatDefaultsFromBase(ComponentStats& st) {
    if (ieq(st.base, "Weapon")) {
        applyCategoryDefaults(5, st);
        st.material = MaterialKind::Metal;
        st.damageScale = 0.8f;
    } else if (ieq(st.base, "Wheel")) {
        applyCategoryDefaults(4, st);
        st.material = MaterialKind::Rubber;
        st.damageScale = 0.0f;
    } else if (ieq(st.base, "Battery") || ieq(st.base, "AirTank") || ieq(st.base, "ControlBoard")) {
        applyCategoryDefaults(1, st);
        st.material = MaterialKind::Metal;
        st.damageScale = 0.1f;
    } else {
        applyCategoryDefaults(3, st);
        st.material = MaterialKind::Metal;
        st.damageScale = 0.1f;
    }
}

void parseMaterialSpec(const std::string& raw, MaterialKind& mat, float& scale) {
    std::string s = lower(trim(raw));
    if (s.empty()) return;
    size_t lp = s.find('(');
    std::string name = trim(lp == std::string::npos ? std::string_view(s) : std::string_view(s).substr(0, lp));
    if (name == "rubber") {
        mat = MaterialKind::Rubber;
        scale = 0.0f;
    } else if (name == "arenium") {
        mat = MaterialKind::Arenium;
        scale = 0.5f;
    } else if (name == "metal") {
        mat = MaterialKind::Metal;
        scale = 0.1f;
    }
    if (lp != std::string::npos) {
        size_t rp = s.find(')', lp + 1);
        std::string numStr = trim(rp == std::string::npos
                                      ? std::string_view(s).substr(lp + 1)
                                      : std::string_view(s).substr(lp + 1, rp - lp - 1));
        if (!numStr.empty()) {
            char* endp = nullptr;
            const float val = std::strtof(numStr.c_str(), &endp);
            if (endp != numStr.c_str() && std::isfinite(val) && val >= 0.f) {
                scale = val;
            }
        }
    }
}

void parseNormalSpec(const std::string& raw, bool& bothSides, std::vector<Vec3>& normals) {
    normals.clear();
    std::string s = raw;
    std::replace(s.begin(), s.end(), ',', ' ');
    std::istringstream iss(s);
    std::vector<std::string> tokens;
    std::string tok;
    while (iss >> tok) tokens.push_back(std::move(tok));
    if (tokens.empty()) return;

    size_t idx = 0;
    const std::string t0 = lower(tokens[0]);
    if (t0 == "true" || t0 == "1") {
        bothSides = true;
        idx = 1;
    } else if (t0 == "false" || t0 == "0") {
        bothSides = false;
        idx = 1;
    }
    for (; idx + 2 < tokens.size(); idx += 3) {
        char *e0 = nullptr, *e1 = nullptr, *e2 = nullptr;
        const float x = std::strtof(tokens[idx].c_str(), &e0);
        const float y = std::strtof(tokens[idx + 1].c_str(), &e1);
        const float z = std::strtof(tokens[idx + 2].c_str(), &e2);
        if (e0 == tokens[idx].c_str() || e1 == tokens[idx + 1].c_str() || e2 == tokens[idx + 2].c_str()) break;
        const float len = std::sqrt(x * x + y * y + z * z);
        if (len > 1e-6f) normals.push_back({x / len, y / len, z / len});
    }
}

}  // namespace

void ComponentCatalog::loadTsv(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        std::vector<std::string> cols;
        size_t s = 0;
        while (true) {
            size_t t = line.find('\t', s);
            cols.push_back(line.substr(s, t == std::string::npos ? std::string::npos : t - s));
            if (t == std::string::npos) break;
            s = t + 1;
        }
        if (cols.size() < 2) continue;
        std::string key = normalizeComponentKey(cols[0]);
        std::string model = trim(cols[1]);
        if (key.empty() || model.empty()) continue;
        stockKeys_.insert(key);
        models_[key] = std::move(model);
        if (cols.size() >= 4) {
            std::string master = trim(cols[3]);
            if (!master.empty()) masters_[key] = std::move(master);
        }
    }
}

const ComponentStats* ComponentCatalog::statsFor(const std::string& componentFile) const {
    const std::string key = normalizeComponentKey(componentFile);
    auto it = stats_.find(key);
    return it == stats_.end() ? nullptr : &it->second;
}

void ComponentCatalog::loadStatsTsv(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> c;
        size_t s = 0;
        while (true) {
            size_t t = line.find('\t', s);
            c.push_back(line.substr(s, t == std::string::npos ? std::string::npos : t - s));
            if (t == std::string::npos) break;
            s = t + 1;
        }
        if (c.size() < 6) continue;
        ComponentStats st;
        st.base = canonicalizeBaseClass(c[1]);
        initCombatDefaultsFromBase(st);
        st.speed = static_cast<float>(std::atof(c[2].c_str()));
        st.gain = static_cast<float>(std::atof(c[3].c_str()));
        st.grip = static_cast<float>(std::atof(c[4].c_str()));
        st.resistance = static_cast<float>(std::atof(c[5].c_str()));
        if (c.size() >= 9) {
            st.burstForce = static_cast<float>(std::atof(c[6].c_str()));
            st.burstSpeed = static_cast<float>(std::atof(c[7].c_str()));
            st.burstGain  = static_cast<float>(std::atof(c[8].c_str()));
        }
        if (c.size() >= 16) {
            st.prismaticBody = lower(trim(c[9]));
            st.prismaticAxis[0] = static_cast<float>(std::atof(c[10].c_str()));
            st.prismaticAxis[1] = static_cast<float>(std::atof(c[11].c_str()));
            st.prismaticAxis[2] = static_cast<float>(std::atof(c[12].c_str()));
            st.prismaticLo      = static_cast<float>(std::atof(c[13].c_str()));
            st.prismaticHi      = static_cast<float>(std::atof(c[14].c_str()));
            st.prismaticDamp    = static_cast<float>(std::atof(c[15].c_str()));
        }
        if (c.size() >= 18) {
            st.attachingMesh = lower(trim(c[16]));
            st.contactMesh = lower(trim(c[17]));
        }
        if (c.size() >= 22) {
            st.elecTotal = static_cast<float>(std::atof(c[18].c_str()));
            st.elecRate  = static_cast<float>(std::atof(c[19].c_str()));
            st.airTotal  = static_cast<float>(std::atof(c[20].c_str()));
            st.airRate   = static_cast<float>(std::atof(c[21].c_str()));
        }
        if (c.size() >= 23) st.massOverride = static_cast<float>(std::atof(c[22].c_str()));
        if (c.size() >= 32) {
            const int cat = std::atoi(c[23].c_str());
            if (cat >= 1 && cat <= 6) applyCategoryDefaults(cat, st);
            st.piercing = static_cast<float>(std::atof(c[24].c_str()));
            st.concussion = static_cast<float>(std::atof(c[25].c_str()));
            parseMaterialSpec(c[26], st.material, st.damageScale);
            const float dscale = static_cast<float>(std::atof(c[27].c_str()));
            if (dscale >= 0.f) st.damageScale = dscale;
            const float hp = static_cast<float>(std::atof(c[28].c_str()));
            if (hp > 0.f) st.hitpoints = hp;
            const float fr = static_cast<float>(std::atof(c[29].c_str()));
            if (fr >= 0.f) st.fracture = fr;
            const std::string dm = lower(trim(c[30]));
            if (dm == "0" || dm == "false") st.damageable = false;
            else if (dm == "1" || dm == "true") st.damageable = true;
            if (!trim(c[31]).empty()) parseNormalSpec(c[31], st.normalBothSides, st.edgeNormals);
        }
        const std::string key = normalizeComponentKey(c[0]);
        stockKeys_.insert(key);
        if (st.masterBody.empty()) {
            if (auto mit = masters_.find(key); mit != masters_.end()) st.masterBody = mit->second;
        }
        stats_[key] = std::move(st);
    }
}

void ComponentCatalog::ingestTxt(const std::string& relPath, std::string_view text) {
    const std::string key = normalizeComponentKey(relPath);
    RawTxt rt;
    rt.stem = stemFromKey(key);
    rt.origPath = normalizeCanonicalPath(relPath);
    rt.kv = parseTxtKv(text);
    auto sit = stemToKey_.find(rt.stem);
    if (sit == stemToKey_.end() || componentKeyTier(key) >= componentKeyTier(sit->second)) {
        stemToKey_[rt.stem] = key;
    }
    rawTxts_[key] = std::move(rt);
}

void ComponentCatalog::loadTxtMemory(const std::string& relPath, std::string_view text) {
    ingestTxt(relPath, text);
    rebuildFromRawTxts();
}

bool ComponentCatalog::loadCfz(const std::string& cfzPath) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists(cfzPath, ec) || ec) return false;
    const auto sz = fs::file_size(cfzPath, ec);
    if (ec || sz < 16) return false;
    {
        char magic[4] = {};
        std::ifstream mf(cfzPath, std::ios::binary);
        if (!mf.read(magic, 4) || std::memcmp(magic, "CFL3", 4) != 0) return false;
    }
    try {
        const std::vector<CfzEntry> entries = loadCfzFile(cfzPath);
        size_t count = 0;
        for (const CfzEntry& e : entries) {
            if (e.name.size() < 4) continue;
            const std::string ext = lower(e.name.substr(e.name.size() - 4));
            if (ext != ".txt") continue;
            const std::string_view sv(reinterpret_cast<const char*>(e.data.data()), e.data.size());
            ingestTxt(e.name, sv);
            ++count;
        }
        if (count > 0) rebuildFromRawTxts();
        return count > 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "warning: loadCfz(%s): %s\n", cfzPath.c_str(), e.what());
        return false;
    }
}

size_t ComponentCatalog::loadAllCfz(const std::string& assetsRoot) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path root(assetsRoot);
    if (!fs::is_directory(root, ec) || ec) return 0;

    size_t loaded = 0;
    const fs::path baseCfz = root / "Components.cfz";
    if (loadCfz(baseCfz.string())) ++loaded;

    std::vector<fs::path> extras;
    for (const auto& entry : fs::directory_iterator(root, fs::directory_options::skip_permission_denied, ec)) {
        if (ec) { ec.clear(); continue; }
        std::error_code fe;
        if (!entry.is_regular_file(fe) || fe) continue;
        const fs::path p = entry.path();
        if (lower(p.extension().string()) != ".cfz") continue;
        const std::string fname = lower(p.filename().string());
        if (fname == "components.cfz" || fname == "ra2.cfz") continue;
        extras.push_back(p);
    }
    std::sort(extras.begin(), extras.end(), [](const fs::path& a, const fs::path& b) {
        return lower(a.filename().string()) < lower(b.filename().string());
    });
    for (const fs::path& p : extras) {
        if (loadCfz(p.string())) ++loaded;
    }
    return loaded;
}

void ComponentCatalog::loadStatsDir(const std::string& componentsDir) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::exists(componentsDir, ec) || ec) return;
    size_t count = 0;
    try {
        for (const auto& entry : fs::recursive_directory_iterator(
                 componentsDir, fs::directory_options::skip_permission_denied, ec)) {
            if (ec) { ec.clear(); continue; }
            std::error_code fe;
            if (!entry.is_regular_file(fe) || fe) continue;
            if (lower(entry.path().extension().string()) != ".txt") continue;
            std::string rel = fs::relative(entry.path(), componentsDir, fe).generic_string();
            if (fe || rel.empty()) continue;
            std::ifstream f(entry.path(), std::ios::binary);
            if (!f) continue;
            std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            ingestTxt(rel, content);
            ++count;
        }
    } catch (...) {
    }
    if (count > 0) rebuildFromRawTxts();
}

void ComponentCatalog::rebuildFromRawTxts() {
    for (const auto& [key, rt] : rawTxts_) {
        std::map<std::string, std::string> merged;
        std::vector<std::string> chain;
        std::string curKey = key;
        for (int depth = 0; depth < 8; ++depth) {
            auto it = rawTxts_.find(curKey);
            if (it == rawTxts_.end()) break;
            chain.push_back(curKey);
            auto mit = it->second.kv.find("master");
            if (mit == it->second.kv.end() || mit->second.empty()) break;

            // `master =` normally names the master rigid body inside the component's .gmf
            // (e.g. `ztek2.txt` has `master = etek` even when `etek.txt` also exists in DSL 2.1).
            // Treat `master =` as a .txt inheritance reference only when it ends with `.txt`, contains a
            // path separator, or when the child entry has no `base` key of its own.
            std::string mraw = trim(mit->second);
            std::string mlow = lower(mraw);
            std::replace(mlow.begin(), mlow.end(), '/', '\\');
            const bool hasTxtExt = mlow.size() > 4 && mlow.substr(mlow.size() - 4) == ".txt";
            const bool hasSlash = mlow.find('\\') != std::string::npos;
            const bool lacksBase = it->second.kv.find("base") == it->second.kv.end();
            if (!hasTxtExt && !hasSlash && !lacksBase) break;

            std::string nextKey;
            std::string normMaster = normalizeComponentKey(mlow);
            if (rawTxts_.find(normMaster) != rawTxts_.end()) {
                nextKey = normMaster;
            } else {
                std::string mstem = mlow;
                if (mstem.size() > 4 && mstem.substr(mstem.size() - 4) == ".txt") {
                    mstem.resize(mstem.size() - 4);
                }
                auto sit = stemToKey_.find(mstem);
                if (sit != stemToKey_.end()) nextKey = sit->second;
            }
            if (nextKey.empty() || nextKey == curKey ||
                std::find(chain.begin(), chain.end(), nextKey) != chain.end()) {
                break;
            }
            curKey = std::move(nextKey);
        }

        for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
            for (const auto& [k, v] : rawTxts_.at(*it).kv) merged[k] = v;
        }

        // Preserve rigid-body master name for GMF mount alignment.
        if (auto mit = merged.find("master"); mit != merged.end() && !mit->second.empty()) {
            std::string mlow = lower(mit->second);
            const bool isExplicitTxtRef = (mlow.size() > 4 && mlow.substr(mlow.size() - 4) == ".txt") ||
                                          mlow.find('\\') != std::string::npos ||
                                          mlow.find('/') != std::string::npos;
            if (!isExplicitTxtRef) masters_[key] = mit->second;
        }

        // Resolve dir/model -> models_[key] so custom .cfz and loose .txt components render without a TSV update.
        auto dit = merged.find("dir");
        auto modit = merged.find("model");
        if (dit != merged.end() && modit != merged.end() && !dit->second.empty() && !modit->second.empty()) {
            std::string dir = dit->second;
            std::string mod = modit->second;
            std::replace(dir.begin(), dir.end(), '\\', '/');
            std::replace(mod.begin(), mod.end(), '\\', '/');
            while (!dir.empty() && dir.back() == '/') dir.pop_back();
            while (!mod.empty() && mod.front() == '/') mod.erase(mod.begin());
            if (!dir.empty() && !mod.empty()) models_[key] = dir + "/" + mod;
        }

        auto bit = merged.find("base");
        auto nit = merged.find("name");
        const bool isChassisDef = (nit != merged.end() && lower(nit->second) == "chassis");
        if ((bit == merged.end() || bit->second.empty()) && !isChassisDef &&
            merged.find("damagesounds") == merged.end()) {
            continue;
        }

        ComponentStats st;
        st.base = (bit != merged.end() && !bit->second.empty())
                      ? canonicalizeBaseClass(bit->second)
                      : (isChassisDef ? std::string("Chassis") : std::string());
        if (auto mit = masters_.find(key); mit != masters_.end()) st.masterBody = mit->second;
        initCombatDefaultsFromBase(st);

        // `type =` sets Ghidra-verified category and default hitpoints / fracture thresholds (FUN_004622f0).
        if (auto ty = merged.find("type"); ty != merged.end()) {
            const std::string t = lower(ty->second);
            if (t == "power") applyCategoryDefaults(1, st);
            else if (t == "extenders") applyCategoryDefaults(2, st);
            else if (t == "mechanics") applyCategoryDefaults(3, st);
            else if (t == "mobility") applyCategoryDefaults(4, st);
            else if (t == "weapons") applyCategoryDefaults(5, st);
            else if (t == "extras") applyCategoryDefaults(6, st);
        }

        if (auto pit = merged.find("power"); pit != merged.end()) {
            std::string pv = pit->second;
            std::replace(pv.begin(), pv.end(), ',', ' ');
            std::sscanf(pv.c_str(), "%f %f", &st.speed, &st.gain);
        }
        if (auto bu = merged.find("burst"); bu != merged.end()) {
            std::string bv = bu->second;
            std::replace(bv.begin(), bv.end(), ',', ' ');
            std::sscanf(bv.c_str(), "%f %f %f", &st.burstForce, &st.burstSpeed, &st.burstGain);
        }
        if (auto pr = merged.find("prismatic"); pr != merged.end()) {
            std::string pv = pr->second;
            std::replace(pv.begin(), pv.end(), ',', ' ');
            char b0[64] = {}, b1[64] = {};
            if (std::sscanf(pv.c_str(), "%63s %63s %f %f %f %f %f %f",
                            b0, b1, &st.prismaticAxis[0], &st.prismaticAxis[1], &st.prismaticAxis[2],
                            &st.prismaticLo, &st.prismaticHi, &st.prismaticDamp) == 8) {
                st.prismaticBody = lower(b1);
            }
        }
        if (auto git = merged.find("grip"); git != merged.end()) st.grip = static_cast<float>(std::atof(git->second.c_str()));
        if (auto rit = merged.find("resistance"); rit != merged.end()) st.resistance = static_cast<float>(std::atof(rit->second.c_str()));
        if (auto ait = merged.find("attaching"); ait != merged.end()) st.attachingMesh = lower(ait->second);
        if (auto cit = merged.find("contact"); cit != merged.end()) st.contactMesh = lower(cit->second);
        if (auto et = merged.find("electotal"); et != merged.end()) st.elecTotal = static_cast<float>(std::atof(et->second.c_str()));
        if (auto er = merged.find("elecmaxinoutrate"); er != merged.end()) st.elecRate = static_cast<float>(std::atof(er->second.c_str()));
        if (auto at = merged.find("airtotal"); at != merged.end()) st.airTotal = static_cast<float>(std::atof(at->second.c_str()));
        if (auto ar = merged.find("airmaxinoutrate"); ar != merged.end()) st.airRate = static_cast<float>(std::atof(ar->second.c_str()));
        if (auto ms = merged.find("mass"); ms != merged.end()) st.massOverride = static_cast<float>(std::atof(ms->second.c_str()));

        // Explicit combat metadata overrides.
        if (auto hp = merged.find("hitpoints"); hp != merged.end()) {
            const float v = static_cast<float>(std::atof(hp->second.c_str()));
            if (v > 0.f) st.hitpoints = v;
        }
        if (auto fr = merged.find("fracture"); fr != merged.end()) {
            const float v = static_cast<float>(std::atof(fr->second.c_str()));
            if (v >= 0.f) st.fracture = v;
        }
        if (auto dg = merged.find("damageable"); dg != merged.end()) {
            const std::string v = lower(dg->second);
            if (v == "false" || v == "0") st.damageable = false;
            else if (v == "true" || v == "1") st.damageable = true;
        }
        if (auto hd = merged.find("hidden"); hd != merged.end()) {
            const std::string v = lower(hd->second);
            if (v == "true" || v == "1") {
                st.hiddenLevel = 1;
                st.hidden = true;
            } else if (v == "false" || v == "0") {
                st.hiddenLevel = 0;
                st.hidden = false;
            } else {
                const int lv = std::atoi(v.c_str());
                st.hiddenLevel = lv > 0 ? lv : 0;
                st.hidden = st.hiddenLevel > 0;
            }
        }
        st.canonicalFile = rt.origPath;
        st.isStyleVariant = (key.find("\\styles\\") != std::string::npos);
        if (nit != merged.end() && !nit->second.empty()) {
            st.displayName = nit->second;
        } else {
            st.displayName = rt.stem;
        }
        if (auto ds = merged.find("description"); ds != merged.end()) {
            st.description = ds->second;
        }
        if (dit != merged.end() && !dit->second.empty()) {
            if (auto pv = merged.find("preview"); pv != merged.end() && !pv->second.empty()) {
                std::string pdir = dit->second;
                std::string pfile = pv->second;
                std::replace(pdir.begin(), pdir.end(), '\\', '/');
                std::replace(pfile.begin(), pfile.end(), '\\', '/');
                while (!pdir.empty() && pdir.back() == '/') pdir.pop_back();
                while (!pfile.empty() && pfile.front() == '/') pfile.erase(pfile.begin());
                if (!pdir.empty() && !pfile.empty()) st.previewImage = pdir + "/" + pfile;
            }
        }
        if (auto as = merged.find("attachsound"); as != merged.end()) {
            st.attachSound = trim(as->second);
            while (!st.attachSound.empty() && st.attachSound.front() == '"') st.attachSound.erase(st.attachSound.begin());
            while (!st.attachSound.empty() && st.attachSound.back() == '"') st.attachSound.pop_back();
        }
        if (auto so = merged.find("sort"); so != merged.end()) {
            st.sortOrder = static_cast<float>(std::atof(so->second.c_str()));
        }
        if (auto fq = merged.find("frequency"); fq != merged.end()) {
            const float f = static_cast<float>(std::atof(fq->second.c_str()));
            if (std::isfinite(f) && f > 0.f) st.hitFrequency = std::max(1.0f, f);
        }
        if (auto pt = merged.find("passthru"); pt != merged.end()) {
            for (auto& tok : splitCommaTrim(pt->second)) {
                st.passthruMeshes.push_back(lower(tok));
            }
        }
        if (!st.isStyleVariant) {
            if (auto sy = merged.find("styles"); sy != merged.end()) {
                const auto toks = splitCommaTrim(sy->second);
                // Token 0 = label for this base component; remaining tokens alternate (filename, label).
                if (toks.size() >= 3) {
                    st.styleOptions.push_back({toks[0], st.canonicalFile});
                    for (size_t ti = 1; ti + 1 < toks.size(); ti += 2) {
                        std::string fn = lower(toks[ti]);
                        std::replace(fn.begin(), fn.end(), '/', '\\');
                        std::string targetKey;
                        const std::string kStyles = "components\\styles\\" + fn;
                        const std::string kRoot = "components\\" + fn;
                        if (rawTxts_.find(kStyles) != rawTxts_.end()) {
                            targetKey = kStyles;
                        } else if (rawTxts_.find(kRoot) != rawTxts_.end()) {
                            targetKey = kRoot;
                        } else {
                            std::string fstem = stemFromKey(fn);
                            auto sit = stemToKey_.find(fstem);
                            if (sit != stemToKey_.end()) targetKey = sit->second;
                        }
                        if (!targetKey.empty()) {
                            st.styleOptions.push_back({toks[ti + 1], rawTxts_.at(targetKey).origPath});
                        }
                    }
                }
            }
        }
        if (auto pi = merged.find("piercing"); pi != merged.end()) {
            st.piercing = static_cast<float>(std::atof(pi->second.c_str()));
        }
        if (auto co = merged.find("concussion"); co != merged.end()) {
            st.concussion = static_cast<float>(std::atof(co->second.c_str()));
        }
        if (auto mt = merged.find("material"); mt != merged.end()) {
            parseMaterialSpec(mt->second, st.material, st.damageScale);
        }
        if (auto nm = merged.find("normal"); nm != merged.end()) {
            parseNormalSpec(nm->second, st.normalBothSides, st.edgeNormals);
        }
        if (auto dc = merged.find("decal"); dc != merged.end()) {
            std::string dv = dc->second;
            std::replace(dv.begin(), dv.end(), ',', ' ');
            char fn[128] = {};
            float dx = 0.f, dy = 0.f, dz = 0.f, sx = 0.5f, sy = 0.5f;
            int dt = 0;
            const int parsed = std::sscanf(dv.c_str(), "%127s %f %f %f %f %f %d",
                                           fn, &dx, &dy, &dz, &sx, &sy, &dt);
            if (parsed >= 1 && fn[0] != '\0') {
                st.decalFile = lower(fn);
                if (parsed >= 6 && sx > 0.02f && sy > 0.02f) {
                    st.decalSx = sx;
                    st.decalSy = sy;
                }
            }
        }
        if (auto ms = merged.find("motorsound"); ms != merged.end()) {
            std::string v = ms->second;
            while (!v.empty() && (v.front() == ' ' || v.front() == '\t' || v.front() == '"')) v.erase(v.begin());
            while (!v.empty() && (v.back() == ' ' || v.back() == '\t' || v.back() == '"')) v.pop_back();
            st.motorSound = std::move(v);
        }
        if (auto fs = merged.find("firesound"); fs != merged.end()) {
            std::string v = fs->second;
            while (!v.empty() && (v.front() == ' ' || v.front() == '\t' || v.front() == '"')) v.erase(v.begin());
            while (!v.empty() && (v.back() == ' ' || v.back() == '\t' || v.back() == '"')) v.pop_back();
            st.fireSound = std::move(v);
        }
        if (auto ds = merged.find("damagesounds"); ds != merged.end()) {
            const std::string& raw = ds->second;
            size_t start = 0;
            while (start <= raw.size()) {
                size_t comma = raw.find(',', start);
                if (comma == std::string::npos) comma = raw.size();
                std::string tok = raw.substr(start, comma - start);
                while (!tok.empty() && (tok.front() == ' ' || tok.front() == '\t' || tok.front() == '"')) tok.erase(tok.begin());
                while (!tok.empty() && (tok.back() == ' ' || tok.back() == '\t' || tok.back() == '"')) tok.pop_back();
                if (!tok.empty()) st.damageSounds.push_back(std::move(tok));
                if (comma == raw.size()) break;
                start = comma + 1;
            }
        }

        stats_[key] = std::move(st);
    }
}

std::string ComponentCatalog::modelFor(const std::string& componentFile) const {
    const std::string key = normalizeComponentKey(componentFile);
    auto it = models_.find(key);
    return it == models_.end() ? std::string() : it->second;
}

std::string ComponentCatalog::masterFor(const std::string& componentFile) const {
    const std::string key = normalizeComponentKey(componentFile);
    auto it = masters_.find(key);
    return it == masters_.end() ? std::string() : it->second;
}

std::string ComponentCatalog::canonicalFileFor(const std::string& componentFile) const {
    const std::string key = normalizeComponentKey(componentFile);
    auto it = rawTxts_.find(key);
    if (it != rawTxts_.end() && !it->second.origPath.empty()) return it->second.origPath;
    return normalizeCanonicalPath(componentFile);
}

std::vector<std::string> ComponentCatalog::fallbackCandidatesFor(const std::string& baseType,
                                                                 const std::string& missingFile) const {
    auto tokenizeStem = [](const std::string& stem) {
        std::vector<std::string> toks;
        std::string cur;
        for (char ch : stem) {
            const unsigned char uch = static_cast<unsigned char>(ch);
            if (std::isalnum(uch)) {
                cur.push_back(static_cast<char>(std::tolower(uch)));
            } else {
                if (cur.size() >= 2) toks.push_back(std::move(cur));
                cur.clear();
            }
        }
        if (cur.size() >= 2) toks.push_back(std::move(cur));
        std::sort(toks.begin(), toks.end());
        toks.erase(std::unique(toks.begin(), toks.end()), toks.end());
        return toks;
    };

    const std::vector<std::string> missingToks = tokenizeStem(stemFromKey(normalizeComponentKey(missingFile)));

    struct Candidate {
        std::string key;
        bool isStock = false;
        bool isStyle = false;
        int overlap = 0;
    };
    std::vector<Candidate> cands;
    for (const auto& [key, modelRel] : models_) {
        if (modelRel.empty()) continue;
        auto sit = stats_.find(key);
        if (sit == stats_.end() || !ieq(sit->second.base, baseType)) continue;
        const std::vector<std::string> candToks = tokenizeStem(stemFromKey(key));
        int overlap = 0;
        for (const std::string& mt : missingToks) {
            if (std::binary_search(candToks.begin(), candToks.end(), mt)) ++overlap;
        }
        Candidate cd;
        cd.key = key;
        cd.isStock = (stockKeys_.count(key) > 0);
        cd.isStyle = sit->second.isStyleVariant || (key.find("\\styles\\") != std::string::npos);
        cd.overlap = overlap;
        cands.push_back(std::move(cd));
    }

    std::sort(cands.begin(), cands.end(), [](const Candidate& a, const Candidate& b) {
        if (a.isStock != b.isStock) return a.isStock > b.isStock;
        if (a.isStyle != b.isStyle) return a.isStyle < b.isStyle;
        if (a.overlap != b.overlap) return a.overlap > b.overlap;
        return a.key < b.key;
    });

    std::vector<std::string> out;
    out.reserve(cands.size());
    for (const Candidate& cd : cands) {
        out.push_back(canonicalFileFor(cd.key));
    }
    return out;
}

std::vector<ComponentCatalog::CatalogItem> ComponentCatalog::catalogItemsForCategory(int category, bool includeCheatbot2) const {
    std::vector<CatalogItem> out;
    for (const auto& [key, st] : stats_) {
        if (st.isStyleVariant || !isTopLevelComponentKey(key)) continue;
        if (st.hiddenLevel != 0 && !(includeCheatbot2 && st.hiddenLevel == 2)) continue;
        if (st.base.empty() || ieq(st.base, "Chassis")) continue;
        if (st.category != category) continue;
        if (models_.find(key) == models_.end()) continue;
        out.push_back({key, st.canonicalFile, &st});
    }
    std::sort(out.begin(), out.end(), [](const CatalogItem& a, const CatalogItem& b) {
        if (a.stats->sortOrder != b.stats->sortOrder) return a.stats->sortOrder < b.stats->sortOrder;
        const std::string na = lower(a.stats->displayName);
        const std::string nb = lower(b.stats->displayName);
        if (na != nb) return na < nb;
        return a.key < b.key;
    });
    return out;
}

namespace {

int resolveMasterBodyIndex(const GmfModel& model, const std::string& masterName) {
    if (!masterName.empty()) {
        for (size_t i = 0; i < model.allBodies.size(); ++i) {
            if (!model.allBodies[i].isSubBody && PlacedPart::ieq(model.allBodies[i].name, masterName)) {
                return static_cast<int>(i);
            }
        }
        for (size_t i = 0; i < model.allBodies.size(); ++i) {
            if (PlacedPart::ieq(model.allBodies[i].name, masterName)) {
                return static_cast<int>(i);
            }
        }
    }
    int rootCount = 0;
    int lastRoot = -1;
    for (size_t i = 0; i < model.allBodies.size(); ++i) {
        if (!model.allBodies[i].isSubBody) {
            ++rootCount;
            lastRoot = static_cast<int>(i);
        }
    }
    return rootCount == 1 ? lastRoot : -1;
}

bool hasDisplayGeometry(const GmfModel& model, const std::string& dispName, bool useDisp) {
    if (dispName.empty()) return false;
    for (const GmfObject& o : model.objects) {
        if ((o.type == 2 || o.type == 24) && PlacedPart::ieq(o.name, dispName)) {
            if (!o.mesh.faces.empty()) return true;
            break;
        }
    }
    if (useDisp) {
        for (const GmfObject& c : model.objects) {
            if ((c.type == 2 || c.type == 24) && !c.mesh.faces.empty() && PlacedPart::ieq(c.parent, dispName)) {
                return true;
            }
        }
    }
    return false;
}

Mat4 masterFirstChildLocalTm(const GmfModel& model, int masterIdx) {
    if (masterIdx < 0 || static_cast<size_t>(masterIdx) >= model.allBodies.size()) return Mat4{};
    const GmfBodyTm& master = model.allBodies[static_cast<size_t>(masterIdx)];
    const std::string& masterDisp = master.useDisp ? master.dispproxy : master.name;
    if (hasDisplayGeometry(model, masterDisp, master.useDisp)) return Mat4{};

    for (size_t k = static_cast<size_t>(masterIdx) + 1;
         k < model.allBodies.size() && model.allBodies[k].isSubBody; ++k) {
        const GmfBodyTm& sb = model.allBodies[k];
        const std::string& subDisp = sb.useDisp ? sb.dispproxy : sb.name;
        if (!hasDisplayGeometry(model, subDisp, sb.useDisp)) continue;
        const GmfObject* src = nullptr;
        for (const GmfObject& o : model.objects) {
            if ((o.type == 2 || o.type == 24) && PlacedPart::ieq(o.name, sb.name)) {
                src = &o;
                break;
            }
        }
        if (!src) {
            const std::string& colName =
                ((sb.shapeType == 3 || sb.shapeType == 6) && !sb.geoproxy.empty()) ? sb.geoproxy : sb.name;
            for (const GmfObject& o : model.objects) {
                if ((o.type == 2 || o.type == 24) && PlacedPart::ieq(o.name, colName)) {
                    src = &o;
                    break;
                }
            }
        }
        return src ? orthonormalizeRigid(src->localTm) : Mat4{};
    }
    return Mat4{};
}

}  // namespace

Mat4 masterBodyTmFor(const GmfModel& model, const std::string& masterName, std::string* outBodyName) {
    const int idx = resolveMasterBodyIndex(model, masterName);
    if (idx < 0) {
        if (outBodyName) outBodyName->clear();
        return Mat4{};
    }
    const GmfBodyTm& b = model.allBodies[static_cast<size_t>(idx)];
    if (outBodyName) *outBodyName = b.name;
    return orthonormalizeRigid(b.tm);
}

Mat4 computeOwnMountFrame(const GmfModel& model, const std::string& masterName, const GmfObject* own) {
    if (!own) return Mat4{};
    const int masterIdx = resolveMasterBodyIndex(model, masterName);
    if (masterIdx < 0) return own->tm;
    const Mat4 masterTm = orthonormalizeRigid(model.allBodies[static_cast<size_t>(masterIdx)].tm);
    if (!own->attachHost.empty()) {
        const GmfBodyTm* hb = nullptr;
        for (const GmfBodyTm& b : model.allBodies) {
            if (!b.isSubBody && PlacedPart::ieq(b.name, own->attachHost)) {
                hb = &b;
                break;
            }
        }
        if (!hb) {
            for (const GmfBodyTm& b : model.allBodies) {
                if (PlacedPart::ieq(b.name, own->attachHost)) {
                    hb = &b;
                    break;
                }
            }
        }
        if (hb) return own->tm * inverseAffine(orthonormalizeRigid(hb->tm)) * masterTm;
        return own->tm * masterTm;
    }
    const Mat4 firstChildLocal = masterFirstChildLocalTm(model, masterIdx);
    return own->tm * inverseAffine(firstChildLocal) * masterTm;
}

Mat4 computeBurstHingeDelta(const GmfModel& model, const GmfHinge& h, const Mat4& motorWorld, float burstStart) {
    auto dot3 = [](Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
    auto cross3 = [](Vec3 a, Vec3 b) {
        return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };
    auto norm3 = [&](Vec3 v) {
        const float l = std::sqrt(dot3(v, v));
        return l > 1e-8f ? Vec3{v.x / l, v.y / l, v.z / l} : Vec3{0.f, 0.f, 1.f};
    };
    auto rotVec = [&](Vec3 v, Vec3 ax, float a) {
        const float c = std::cos(a);
        const float s = std::sin(a);
        const float d = dot3(ax, v);
        const Vec3 cr = cross3(ax, v);
        return Vec3{
            v.x * c + cr.x * s + ax.x * d * (1.f - c),
            v.y * c + cr.y * s + ax.y * d * (1.f - c),
            v.z * c + cr.z * s + ax.z * d * (1.f - c),
        };
    };
    auto xformDir = [](Vec3 v, const Mat4& m) {
        return Vec3{
            v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0],
            v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1],
            v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2],
        };
    };
    auto xformPt = [&](Vec3 p, const Mat4& m) {
        const Vec3 d = xformDir(p, m);
        return Vec3{d.x + m.m[3][0], d.y + m.m[3][1], d.z + m.m[3][2]};
    };

    const Vec3 ax = norm3(h.axis);
    const Vec3 axW = norm3(xformDir(ax, motorWorld));
    // Matches FUN_00525830 (_DAT_006abfc8 = 0.57) + FUN_004808a0 canonical basis.
    const Vec3 perpW = (std::fabs(axW.x) >= 0.57f)
        ? norm3({-axW.z, 0.f, axW.x})
        : norm3({0.f, axW.z, -axW.y});
    const Vec3 vZ{-axW.x, -axW.y, -axW.z};
    const Vec3 vY = perpW;
    const Vec3 vX = norm3(cross3(vY, vZ));

    const Vec3 vXr = rotVec(vX, axW, burstStart);
    const Vec3 vYr = rotVec(vY, axW, burstStart);
    const Vec3 vZr = rotVec(vZ, axW, burstStart);

    Mat4 wAxle;
    wAxle.m[0][0] = vXr.x; wAxle.m[0][1] = vXr.y; wAxle.m[0][2] = vXr.z;
    wAxle.m[1][0] = vYr.x; wAxle.m[1][1] = vYr.y; wAxle.m[1][2] = vYr.z;
    wAxle.m[2][0] = vZr.x; wAxle.m[2][1] = vZr.y; wAxle.m[2][2] = vZr.z;

    Mat4 axleBodyTm;
    for (const GmfBodyTm& b : model.allBodies) {
        if (PlacedPart::ieq(b.name, h.b2)) {
            axleBodyTm = orthonormalizeRigid(b.tm);
            break;
        }
    }
    const Mat4 invAxleBodyTm = inverseAffine(axleBodyTm);
    const Vec3 pivW = xformPt(h.point, motorWorld);
    const Vec3 pivLocal = xformPt(h.point, invAxleBodyTm);
    const Vec3 pivRot = xformDir(pivLocal, wAxle);
    wAxle.m[3][0] = pivW.x - pivRot.x;
    wAxle.m[3][1] = pivW.y - pivRot.y;
    wAxle.m[3][2] = pivW.z - pivRot.z;

    return invAxleBodyTm * wAxle * inverseAffine(motorWorld);
}

bool computeLimitedMotorGravityDelta(const GmfModel& model, const GmfHinge& h,
                                     const Mat4& motorWorld, Mat4& outDelta) {
    if (!h.isLimited || std::fabs(h.maxLimit - h.minLimit) < 0.02f) return false;

    const GmfBodyTm* b2 = nullptr;
    for (const GmfBodyTm& b : model.allBodies) {
        if (PlacedPart::ieq(b.name, h.b2)) {
            b2 = &b;
            break;
        }
    }
    if (!b2) return false;

    const std::string& meshName = !b2->geoproxy.empty() ? b2->geoproxy : b2->name;
    const GmfObject* geomObj = nullptr;
    for (const GmfObject& o : model.objects) {
        if ((o.type == 2 || o.type == 24) && !o.mesh.verts.empty() && PlacedPart::ieq(o.name, meshName)) {
            geomObj = &o;
            break;
        }
    }
    if (!geomObj && !b2->geoproxy.empty()) {
        for (const GmfObject& o : model.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.verts.empty() && PlacedPart::ieq(o.name, b2->name)) {
                geomObj = &o;
                break;
            }
        }
    }
    if (!geomObj) return false;

    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (const Vec3& v : geomObj->mesh.verts) {
        sx += v.x;
        sy += v.y;
        sz += v.z;
    }
    const double invN = 1.0 / static_cast<double>(geomObj->mesh.verts.size());
    const Vec3 comLocal{static_cast<float>(sx * invN),
                        static_cast<float>(sy * invN),
                        static_cast<float>(sz * invN)};

    auto dot3 = [](Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
    auto cross3 = [](Vec3 a, Vec3 b) {
        return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };
    auto norm3 = [&](Vec3 v) {
        const float l = std::sqrt(dot3(v, v));
        return l > 1e-8f ? Vec3{v.x / l, v.y / l, v.z / l} : Vec3{0.f, 0.f, 0.f};
    };
    auto xformDir = [](Vec3 v, const Mat4& m) {
        return Vec3{
            v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0],
            v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1],
            v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2],
        };
    };
    auto xformPt = [&](Vec3 p, const Mat4& m) {
        const Vec3 d = xformDir(p, m);
        return Vec3{d.x + m.m[3][0], d.y + m.m[3][1], d.z + m.m[3][2]};
    };

    const Mat4 b2Tm = orthonormalizeRigid(b2->tm);
    const Vec3 comModel = xformPt(comLocal, b2Tm);

    const Vec3 axW = norm3(xformDir(h.axis, motorWorld));
    if (dot3(axW, axW) < 0.5f) return false;
    const Vec3 ptW = xformPt(h.point, motorWorld);
    const Vec3 comW = xformPt(comModel, motorWorld);

    const Vec3 rW{comW.x - ptW.x, comW.y - ptW.y, comW.z - ptW.z};
    const float rDotAx = dot3(rW, axW);
    const Vec3 rPerp{rW.x - rDotAx * axW.x, rW.y - rDotAx * axW.y, rW.z - rDotAx * axW.z};
    const float rPerpLen = std::sqrt(dot3(rPerp, rPerp));
    if (rPerpLen < 2e-3f) return false;

    const Vec3 g{0.f, -1.f, 0.f};
    const float gDotAx = dot3(g, axW);
    const Vec3 gPerp{g.x - gDotAx * axW.x, g.y - gDotAx * axW.y, g.z - gDotAx * axW.z};
    const float gPerpLen = std::sqrt(dot3(gPerp, gPerp));
    if (gPerpLen < 0.1f) return false;

    const Vec3 uR{rPerp.x / rPerpLen, rPerp.y / rPerpLen, rPerp.z / rPerpLen};
    const Vec3 uG{gPerp.x / gPerpLen, gPerp.y / gPerpLen, gPerp.z / gPerpLen};
    // Row-vector rotationAxisAngle(ax, +a) rotates perpendicular vector v toward (ax x v).
    float ang = std::atan2(dot3(axW, cross3(uR, uG)), dot3(uR, uG));
    const float lo = std::min(h.minLimit, h.maxLimit);
    const float hi = std::max(h.minLimit, h.maxLimit);
    ang = std::clamp(ang, lo, hi);
    if (std::fabs(ang) < 1e-3f) return false;

    outDelta = translation({-h.point.x, -h.point.y, -h.point.z}) *
               rotationAxisAngle(h.axis, ang) *
               translation(h.point);
    return true;
}

float computeComponentMassKg(const GmfModel& model, const std::string& masterName, float massOverride) {
    std::vector<std::pair<std::string, float>> roots;
    for (const GmfBodyTm& b : model.allBodies) {
        const float bm = (b.mass > 0.f && std::isfinite(b.mass)) ? b.mass : 0.f;
        if (!b.isSubBody || roots.empty()) {
            roots.emplace_back(b.name, bm);
        } else {
            roots.back().second += bm;
        }
    }
    const bool hasOverride = (massOverride > 0.f && std::isfinite(massOverride));
    if (!roots.empty()) {
        if (hasOverride) {
            size_t masterIdx = 0;
            if (!masterName.empty()) {
                for (size_t r = 0; r < roots.size(); ++r) {
                    if (PlacedPart::ieq(roots[r].first, masterName)) {
                        masterIdx = r;
                        break;
                    }
                }
            }
            roots[masterIdx].second = massOverride;
        }
        float total = 0.f;
        for (const auto& [name, m] : roots) {
            (void)name;
            total += m;
        }
        return total;
    }
    if (hasOverride) return massOverride;
    float fallback = 0.f;
    for (const GmfBody& b : model.bodies) {
        if (b.mass > 0.f && std::isfinite(b.mass)) fallback += b.mass;
    }
    return fallback;
}

bool isAttachPointOnMovingBody(const GmfModel& model, int mountId, const std::string& movingBody,
                               const std::string& defaultAttachingBody) {
    const GmfObject* ap = model.attachPoint(mountId);
    if (!ap || movingBody.empty()) return false;

    auto matchesMovingBodyDirect = [&](const std::string& name) -> bool {
        if (name.empty()) return false;
        if (PlacedPart::ieq(name, movingBody)) return true;
        for (const GmfBody& b : model.bodies) {
            if (PlacedPart::ieq(b.name, movingBody) &&
                !b.geoproxy.empty() && PlacedPart::ieq(b.geoproxy, name)) {
                return true;
            }
        }
        std::string curRoot;
        for (const GmfBodyTm& b : model.allBodies) {
            if (!b.isSubBody) curRoot = b.name;
            if (PlacedPart::ieq(curRoot, movingBody)) {
                if (PlacedPart::ieq(b.name, name) ||
                    (!b.geoproxy.empty() && PlacedPart::ieq(b.geoproxy, name)) ||
                    (!b.dispproxy.empty() && PlacedPart::ieq(b.dispproxy, name))) {
                    return true;
                }
            }
        }
        return false;
    };

    auto hostMatchesMovingBody = [&](const std::string& name) -> bool {
        if (name.empty()) return false;
        if (matchesMovingBodyDirect(name)) return true;
        const GmfObject* cur = nullptr;
        for (const GmfObject& o : model.objects) {
            if (PlacedPart::ieq(o.name, name)) { cur = &o; break; }
        }
        for (int depth = 0; cur && depth < 16; ++depth) {
            if (matchesMovingBodyDirect(cur->name)) return true;
            if (cur->parent.empty()) break;
            const GmfObject* next = nullptr;
            for (const GmfObject& o : model.objects) {
                if (PlacedPart::ieq(o.name, cur->parent)) { next = &o; break; }
            }
            cur = next;
        }
        return false;
    };

    if (!ap->attachHost.empty()) {
        return hostMatchesMovingBody(ap->attachHost);
    }

    // Retail FUN_0045ebd0 / FUN_0045d690 / FUN_0045d6e0: when an attach point has no explicit
    // `Host =` (FUN_0045ecf0 == 0), children weld onto the parent component's `attaching =` body.
    if (!defaultAttachingBody.empty()) {
        return hostMatchesMovingBody(defaultAttachingBody);
    }

    if (!ap->parent.empty() && hostMatchesMovingBody(ap->parent)) {
        return true;
    }

    bool anyAttachHostedOnMoving = false;
    for (const GmfObject& o : model.objects) {
        if (o.attachId >= 0 && !o.attachHost.empty() && hostMatchesMovingBody(o.attachHost)) {
            anyAttachHostedOnMoving = true;
            break;
        }
    }
    if (anyAttachHostedOnMoving) {
        return false;
    }

    const std::string kindLow = lower(ap->attachKind);
    return kindLow.find("axle_m") != std::string::npos ||
           kindLow.find("generic_m") != std::string::npos;
}

bool isHingedComponentMountedOnB2(const GmfModel& /*model*/, const std::string& masterBody,
                                  const GmfHinge& hg) {
    if (hg.b1.empty() || hg.b2.empty() || PlacedPart::ieq(hg.b1, hg.b2)) return false;
    if (masterBody.empty()) return false;
    return PlacedPart::ieq(masterBody, hg.b2) && !PlacedPart::ieq(masterBody, hg.b1);
}

bool isAttachPointOnFreeHingeBody(const GmfModel& model, const std::string& masterBody,
                                  int childParentMountId, const GmfHinge& hg,
                                  const std::string& defaultAttachingBody) {
    if (isHingedComponentMountedOnB2(model, masterBody, hg)) {
        return !isAttachPointOnMovingBody(model, childParentMountId, hg.b2, defaultAttachingBody);
    }
    return isAttachPointOnMovingBody(model, childParentMountId, hg.b2, defaultAttachingBody);
}

Mat4 computeParentAttachTm(const GmfModel& parentModel,
                           const std::string& parentMasterName,
                           const GmfObject* pp,
                           const std::string& parentHingeHost,
                           const Mat4& parentHingeDelta) {
    if (!pp) return Mat4{};
    if (!parentHingeHost.empty() && PlacedPart::ieq(pp->attachHost, parentHingeHost)) {
        return pp->tm * parentHingeDelta;
    }
    if (pp->attachHost.empty()) {
        return pp->tm * masterBodyTmFor(parentModel, parentMasterName);
    }
    return pp->tm;
}

Mat4 computeChildTargetTm(const GmfModel& parentModel,
                          const std::string& parentMasterName,
                          const GmfObject* pp,
                          const std::string& parentHingeHost,
                          const Mat4& parentHingeDelta,
                          const Mat4& parentWorld,
                          const Vec3& childPos,
                          const float childQuat[4]) {
    Mat4 flip;  // mating frames face each other: 180 degrees about the mount's local Y
    flip.m[0][0] = -1.f;
    flip.m[2][2] = -1.f;

    const Mat4 parentTm = computeParentAttachTm(
        parentModel, parentMasterName, pp, parentHingeHost, parentHingeDelta);
    const Mat4 parentApWorld = parentTm * parentWorld;

    const float qLen2 = childQuat[0] * childQuat[0] + childQuat[1] * childQuat[1] +
                        childQuat[2] * childQuat[2] + childQuat[3] * childQuat[3];
    const bool hasNonIdentQuat = qLen2 > 1e-8f &&
                                 (std::fabs(childQuat[0]) > 1e-4f ||
                                  std::fabs(childQuat[1]) > 1e-4f ||
                                  std::fabs(childQuat[2]) > 1e-4f);

    Mat4 target;
    if (!hasNonIdentQuat || !pp) {
        target = flip * parentApWorld;
    } else {
        const float invLen = 1.0f / std::sqrt(qLen2);
        const Mat4 qm = fromQuat(childQuat[0] * invLen, childQuat[1] * invLen,
                                 childQuat[2] * invLen, childQuat[3] * invLen);
        auto findHostBodyTm = [&](const std::string& name) -> Mat4 {
            for (const GmfBodyTm& b : parentModel.allBodies) {
                if (!b.isSubBody && PlacedPart::ieq(b.name, name)) return orthonormalizeRigid(b.tm);
            }
            for (const GmfBodyTm& b : parentModel.allBodies) {
                if (PlacedPart::ieq(b.name, name)) return orthonormalizeRigid(b.tm);
            }
            return Mat4{};
        };
        Mat4 apInHost;
        Mat4 hostInModel;
        if (!parentHingeHost.empty() && PlacedPart::ieq(pp->attachHost, parentHingeHost)) {
            const Mat4 hb = findHostBodyTm(parentHingeHost);
            apInHost = pp->tm * inverseAffine(hb);
            hostInModel = hb * parentHingeDelta;
        } else if (!pp->attachHost.empty()) {
            const Mat4 hb = findHostBodyTm(pp->attachHost);
            apInHost = pp->tm * inverseAffine(hb);
            hostInModel = hb;
        } else {
            apInHost = pp->tm;
            hostInModel = masterBodyTmFor(parentModel, parentMasterName);
        }
        Mat4 apLocalRot = apInHost;
        apLocalRot.m[3][0] = apLocalRot.m[3][1] = apLocalRot.m[3][2] = 0.f;
        Mat4 hostWorldRot = hostInModel * parentWorld;
        hostWorldRot.m[3][0] = hostWorldRot.m[3][1] = hostWorldRot.m[3][2] = 0.f;
        target = flip * apLocalRot * qm * hostWorldRot;
        target.m[3][0] = parentApWorld.m[3][0];
        target.m[3][1] = parentApWorld.m[3][1];
        target.m[3][2] = parentApWorld.m[3][2];
    }

    // Retail FUN_004de450 (004de9c5-004de9f9): childPos is an additive bot-space offset.
    target.m[3][0] += childPos.x;
    target.m[3][1] += childPos.y;
    target.m[3][2] += childPos.z;
    return target;
}

AssembledBot assembleBot(const Bot& bot, const ComponentCatalog& catalog, const std::string& componentsDir) {
    AssembledBot out;
    struct CachedGmfEntry {
        std::uintmax_t fileSize = 0;
        long long mtime = 0;
        std::shared_ptr<const GmfModel> model;
    };
    static std::mutex sGmfCacheMtx;
    static std::unordered_map<std::string, CachedGmfEntry> sGmfCache;
    auto loadGmfCached = [&](const std::string& path, bool recordWarning) -> std::shared_ptr<const GmfModel> {
        std::error_code ec;
        const std::uintmax_t fsize = std::filesystem::file_size(path, ec);
        if (ec) return nullptr;
        const auto mtimeTp = std::filesystem::last_write_time(path, ec);
        const long long mtime = ec ? 0LL : static_cast<long long>(mtimeTp.time_since_epoch().count());
        {
            std::lock_guard<std::mutex> lk(sGmfCacheMtx);
            auto it = sGmfCache.find(path);
            if (it != sGmfCache.end() && it->second.fileSize == fsize && it->second.mtime == mtime && it->second.model) {
                return it->second.model;
            }
        }
        try {
            auto loaded = std::make_shared<GmfModel>(loadGmfFile(path));
            std::lock_guard<std::mutex> lk(sGmfCacheMtx);
            if (sGmfCache.size() > 2048) sGmfCache.clear();
            sGmfCache[path] = CachedGmfEntry{fsize, mtime, loaded};
            return loaded;
        } catch (const std::exception& e) {
            if (recordWarning) out.warnings.push_back(path + ": " + e.what());
            return nullptr;
        }
    };
    std::vector<Mat4> world(bot.components.size());
    std::vector<std::shared_ptr<const GmfModel>> models(bot.components.size());
    std::vector<std::string> resolvedFiles(bot.components.size());
    std::vector<std::string> hingeHosts(bot.components.size());
    std::vector<Mat4> hingeDeltas(bot.components.size());
    std::vector<int> chainDepth(bot.components.size(), 0);

    for (size_t i = 0; i < bot.components.size(); ++i) {
        resolvedFiles[i] = bot.components[i].file;
    }

    auto resolveGmfPathOnDisk = [&](const std::string& relGmf) -> std::string {
        std::string path = componentsDir + "/" + relGmf;
        std::error_code ec;
        if (!std::filesystem::is_regular_file(path, ec)) {
            const std::filesystem::path p(path);
            const std::filesystem::path parent = p.parent_path();
            const std::filesystem::path dirStem = parent.filename();
            if (!dirStem.empty()) {
                const std::filesystem::path alt = parent / (dirStem.string() + ".gmf");
                if (std::filesystem::is_regular_file(alt, ec)) {
                    path = alt.string();
                }
            }
        }
        return path;
    };

    for (size_t i = 0; i < bot.components.size(); ++i) {
        const BotComponent& c = bot.components[i];
        if (c.type == "Chassis") {
            PlacedPart p; p.componentIndex = static_cast<int>(i);
            out.parts.push_back(p);
            continue;
        }
        std::string path;
        std::shared_ptr<const GmfModel> m;
        bool usedFallback = false;

        std::string rel = catalog.modelFor(c.file);
        if (!rel.empty()) {
            path = resolveGmfPathOnDisk(rel);
            m = loadGmfCached(path, true);
        }

        if (!m && c.type != "SmartZone") {
            std::vector<int> requiredMounts;
            if (c.mount > 0) requiredMounts.push_back(c.mount);
            for (size_t j = 0; j < bot.components.size(); ++j) {
                if (bot.components[j].parent == static_cast<int>(i) && bot.components[j].parentMount > 0) {
                    requiredMounts.push_back(bot.components[j].parentMount);
                }
            }
            const bool needHinge = c.hasBurstLimits || ieq(c.type, "BurstMotor") || ieq(c.type, "SpinMotor");

            for (const std::string& candFile : catalog.fallbackCandidatesFor(c.type, c.file)) {
                const std::string candRel = catalog.modelFor(candFile);
                if (candRel.empty()) continue;
                const std::string candPath = resolveGmfPathOnDisk(candRel);
                std::shared_ptr<const GmfModel> candModel = loadGmfCached(candPath, false);
                if (!candModel) continue;
                if (needHinge && candModel->hinges.empty()) continue;
                bool mountsOk = true;
                for (int mid : requiredMounts) {
                    // Check for an exact attachId match (GmfModel::attachPoint falls back to `first`).
                    bool found = false;
                    for (const GmfObject& o : candModel->objects) {
                        if (o.type == 21 && o.attachId == mid) {
                            found = true;
                            break;
                        }
                    }
                    if (!found) {
                        mountsOk = false;
                        break;
                    }
                }
                if (!mountsOk) continue;

                resolvedFiles[i] = candFile;
                path = candPath;
                m = candModel;
                usedFallback = true;
                out.warnings.push_back("fallback model for " + c.file + " -> " + candFile);
                break;
            }
        }

        if (!m) {
            if (c.type != "SmartZone") out.warnings.push_back("no model for " + c.file);
            continue;
        }
        models[i] = m;

        // Skip orphaned children whose direct non-chassis parent failed to resolve/load
        // instead of collapsing them onto the chassis origin.
        if (c.parent > 0 && c.parent < static_cast<int>(i) && !models[c.parent]) {
            out.warnings.push_back("skipping orphan " + c.file + " (missing parent " + std::to_string(c.parent) + ")");
            continue;
        }

        // Frame of this part's own mount point (model space) and where it must land.
        constexpr float kPi = 3.14159265358979323846f;
        const GmfObject* own = m->attachPoint(c.mount);
        const Mat4 ownFrame = computeOwnMountFrame(*m, catalog.masterFor(resolvedFiles[i]), own);

        Mat4 target;
        const bool onChassis = c.parent <= 0 || c.parent >= static_cast<int>(i) || !models[c.parent];
        if (onChassis) {
            target = fromQuat(c.quat[0], c.quat[1], c.quat[2], c.quat[3]) *
                     translation({c.pos.x, c.pos.y + c.height, c.pos.z});
        } else {
            const GmfObject* pp = models[c.parent]->attachPoint(c.parentMount);
            if (!pp) out.warnings.push_back("missing parent mount " + std::to_string(c.parentMount) + " for " + c.file);
            target = computeChildTargetTm(
                *models[c.parent],
                catalog.masterFor(resolvedFiles[c.parent]),
                pp,
                hingeHosts[c.parent],
                hingeDeltas[c.parent],
                world[c.parent],
                c.pos,
                c.quat);
        }
        float ang = -c.angle;
        if (onChassis) ang += kPi;
        world[i] = inverseAffine(ownFrame) * rotationZ(ang) * target;

        if (c.hasBurstLimits && !m->hinges.empty()) {
            const GmfHinge& h = m->hinges[0];
            hingeHosts[i] = h.b2;
            hingeDeltas[i] = computeBurstHingeDelta(*m, h, world[i], c.burstStart);
        } else if (c.type == "SpinMotor" && !m->hinges.empty()) {
            const GmfHinge& h = m->hinges[0];
            Mat4 gDelta;
            if (computeLimitedMotorGravityDelta(*m, h, world[i], gDelta)) {
                hingeHosts[i] = h.b2;
                hingeDeltas[i] = gDelta;
            }
        }
        PlacedPart p;
        p.componentIndex = static_cast<int>(i);
        p.resolvedFile = usedFallback ? resolvedFiles[i] : std::string();
        p.modelPath = path;
        p.model = m;
        p.world = world[i];
        p.hingeHost = hingeHosts[i];
        p.hingeDelta = hingeDeltas[i];
        out.parts.push_back(std::move(p));
    }
    return out;
}

}  // namespace ra2
