#include "scene/bot_assembly.hpp"
#include "formats/cfz.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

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
        st.base = trim(c[1]);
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
        stats_[normalizeComponentKey(c[0])] = std::move(st);
    }
}

void ComponentCatalog::ingestTxt(const std::string& relPath, std::string_view text) {
    const std::string key = normalizeComponentKey(relPath);
    RawTxt rt;
    rt.stem = stemFromKey(key);
    rt.origPath = normalizeCanonicalPath(relPath);
    rt.kv = parseTxtKv(text);
    stemToKey_[rt.stem] = key;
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
        st.base = (bit != merged.end() && !bit->second.empty()) ? bit->second : (isChassisDef ? std::string("Chassis") : std::string());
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

std::vector<ComponentCatalog::CatalogItem> ComponentCatalog::catalogItemsForCategory(int category, bool includeCheatbot2) const {
    std::vector<CatalogItem> out;
    for (const auto& [key, st] : stats_) {
        if (st.isStyleVariant) continue;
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

AssembledBot assembleBot(const Bot& bot, const ComponentCatalog& catalog, const std::string& componentsDir) {
    AssembledBot out;
    std::map<std::string, std::shared_ptr<const GmfModel>> cache;
    std::vector<Mat4> world(bot.components.size());
    std::vector<std::shared_ptr<const GmfModel>> models(bot.components.size());
    std::vector<std::string> hingeHosts(bot.components.size());
    std::vector<Vec3> hingeAxes(bot.components.size());
    std::vector<Mat4> hingeDeltas(bot.components.size());
    std::vector<int> chainDepth(bot.components.size(), 0);

    for (size_t i = 0; i < bot.components.size(); ++i) {
        const BotComponent& c = bot.components[i];
        if (c.type == "Chassis") {
            PlacedPart p; p.componentIndex = static_cast<int>(i);
            out.parts.push_back(p);
            continue;
        }
        std::string rel = catalog.modelFor(c.file);
        if (rel.empty()) {
            if (c.type != "SmartZone") out.warnings.push_back("no model for " + c.file);
            continue;
        }
        std::string path = componentsDir + "/" + rel;
        auto& m = cache[path];
        if (!m) {
            try { m = std::make_shared<GmfModel>(loadGmfFile(path)); }
            catch (const std::exception& e) { out.warnings.push_back(path + ": " + e.what()); continue; }
        }
        models[i] = m;

        // Frame of this part's own mount point (model space) and where it must land.
        constexpr float kPi = 3.14159265358979323846f;
        const GmfObject* own = m->attachPoint(c.mount);
        Mat4 ownFrame = own ? own->tm : Mat4{};
        if (own) {
            const Mat4* masterTm = nullptr;
            const std::string masterName = catalog.masterFor(c.file);
            if (!masterName.empty()) {
                for (const GmfBodyTm& b : m->allBodies) {
                    if (ieq(b.name, masterName)) { masterTm = &b.tm; break; }
                }
            }
            if (!masterTm && !m->hasConstraints && m->allBodies.size() == 1) {
                masterTm = &m->allBodies[0].tm;
            }
            if (masterTm) {
                Mat4 bodyRot = *masterTm;
                bodyRot.m[3][0] = bodyRot.m[3][1] = bodyRot.m[3][2] = 0.f;
                const Vec3 pos{ownFrame.m[3][0], ownFrame.m[3][1], ownFrame.m[3][2]};
                ownFrame.m[3][0] = ownFrame.m[3][1] = ownFrame.m[3][2] = 0.f;
                ownFrame = ownFrame * bodyRot;
                ownFrame.m[3][0] = pos.x; ownFrame.m[3][1] = pos.y; ownFrame.m[3][2] = pos.z;
            }
        }

        Mat4 target;
        const bool onChassis = c.parent <= 0 || c.parent >= static_cast<int>(i) || !models[c.parent];
        if (onChassis) {
            target = fromQuat(c.quat[0], c.quat[1], c.quat[2], c.quat[3]) *
                     translation({c.pos.x, c.pos.y + c.height, c.pos.z});
        } else {
            const GmfObject* pp = models[c.parent]->attachPoint(c.parentMount);
            if (!pp) out.warnings.push_back("missing parent mount " + std::to_string(c.parentMount) + " for " + c.file);
            Mat4 flip;  // mating frames face each other: 180 degrees about the mount's local Y
            flip.m[0][0] = -1; flip.m[2][2] = -1;
            Mat4 parentTm = pp ? pp->tm : Mat4{};
            if (pp && !hingeHosts[c.parent].empty() && ieq(pp->attachHost, hingeHosts[c.parent])) {
                const Vec3& ha = hingeAxes[c.parent];
                const float axDot = pp->tm.m[0][0] * ha.x + pp->tm.m[0][1] * ha.y + pp->tm.m[0][2] * ha.z;
                const float axleRoll = axDot >= 0.f ? kPi : 0.f;
                parentTm = rotationZ(axleRoll) * parentTm * hingeDeltas[c.parent];
            }
            target = flip * parentTm * world[c.parent];
        }
        float ang = -c.angle;
        if (onChassis) ang += kPi;
        world[i] = inverseAffine(ownFrame) * rotationZ(ang) * target;

        if (c.hasBurstLimits && !m->hinges.empty()) {
            const GmfHinge& h = m->hinges[0];
            auto dot3 = [](Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
            auto cross3 = [](Vec3 a, Vec3 b) {
                return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
            };
            auto norm3 = [&](Vec3 v) {
                const float l = std::sqrt(dot3(v, v));
                return l > 1e-8f ? Vec3{v.x / l, v.y / l, v.z / l} : Vec3{0, 0, 1};
            };
            const Vec3 ax = norm3(h.axis);
            const auto& W = world[i].m;
            const Vec3 axW = norm3({
                ax.x * W[0][0] + ax.y * W[1][0] + ax.z * W[2][0],
                ax.x * W[0][1] + ax.y * W[1][1] + ax.z * W[2][1],
                ax.x * W[0][2] + ax.y * W[1][2] + ax.z * W[2][2],
            });
            // BotLab / Havok measures burstStart around axW from the canonical perpendicular reference:
            // cross(axW, +Y) when |axW.x| is dominant, else cross(axW, +X).
            const bool xDom = std::fabs(axW.x) > std::fabs(axW.y) && std::fabs(axW.x) > std::fabs(axW.z);
            const Vec3 perpW = xDom ? norm3({-axW.z, 0.f, axW.x}) : norm3({0.f, axW.z, -axW.y});
            // Project model +Y (fallback +X) into the hinge plane in bot space and measure signed angle to perpW around axW.
            Vec3 yW{W[1][0], W[1][1], W[1][2]};
            float dy = dot3(yW, axW);
            yW = {yW.x - dy * axW.x, yW.y - dy * axW.y, yW.z - dy * axW.z};
            if (dot3(yW, yW) < 1e-6f) {
                yW = {W[0][0], W[0][1], W[0][2]};
                dy = dot3(yW, axW);
                yW = {yW.x - dy * axW.x, yW.y - dy * axW.y, yW.z - dy * axW.z};
            }
            yW = norm3(yW);
            const float baseAngle = std::atan2(dot3(cross3(yW, perpW), axW), dot3(yW, perpW));
            const float restAngle = c.burstStart + baseAngle;
            hingeHosts[i] = h.b2;
            hingeAxes[i] = ax;
            hingeDeltas[i] = translation({-h.point.x, -h.point.y, -h.point.z}) *
                             rotationAxisAngle(ax, restAngle) *
                             translation(h.point);
        }
        PlacedPart p;
        p.componentIndex = static_cast<int>(i);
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
