#pragma once
// Scans Arenas/ (.py scripts + .gmf models) for Exhibition match metadata:
// display name, description, preview image path, game-type classification, and stock spawn count.
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "formats/gmf.hpp"

namespace ra2 {

struct ArenaEntry {
    std::string path;         // full path to .gmf
    std::string rel;          // relative path under Arenas/ (forward slashes)
    std::string name;         // display name (from .py `name = "..."`, else filename stem)
    std::string description;  // from .py class docstring
    std::string previewPath;  // full path to preview image (from .py `preview` or *preview* scan)
    bool hasKingZone = false;
    bool isTabletop = false;
    bool isDeathmatch = false;
    int stockSpawns = 0;
};

namespace detail {

inline std::string toLowerStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

inline std::string trimStr(std::string s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

inline std::string normSlash(std::string s) {
    for (char& c : s) {
        if (c == '\\') c = '/';
    }
    return s;
}

inline bool extractQuotedVal(const std::string& s, size_t start, std::string& out, size_t* endPos = nullptr) {
    size_t q = std::string::npos;
    char qc = 0;
    for (size_t i = start; i < s.size(); ++i) {
        if (s[i] == '"' || s[i] == '\'') {
            q = i;
            qc = s[i];
            break;
        }
    }
    if (q == std::string::npos) return false;
    std::string res;
    for (size_t i = q + 1; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            res.push_back(s[++i]);
            continue;
        }
        if (s[i] == qc) {
            out = std::move(res);
            if (endPos) *endPos = i + 1;
            return true;
        }
        res.push_back(s[i]);
    }
    return false;
}

struct PyArenaMeta {
    std::string name;
    std::string description;
    std::string preview;
    std::set<std::string> gameTypes;
    std::string gmfRelLow;
    bool inList = true;
};

inline void parseArenaPyFile(const std::filesystem::path& pyPath, std::vector<PyArenaMeta>& out) {
    std::ifstream f(pyPath);
    if (!f) return;
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) lines.push_back(std::move(line));

    bool inClass = false;
    bool inHeader = false;
    bool checkedDoc = false;
    PyArenaMeta cur;
    auto flushCur = [&]() {
        if (inClass && !cur.gmfRelLow.empty() && cur.inList) {
            out.push_back(cur);
        }
        cur = PyArenaMeta{};
    };

    for (size_t li = 0; li < lines.size(); ++li) {
        const std::string t = trimStr(lines[li]);
        if (t.empty() || t[0] == '#') continue;

        if (t.rfind("class ", 0) == 0) {
            flushCur();
            inClass = true;
            inHeader = true;
            checkedDoc = false;
            continue;
        }
        if (!inClass) continue;
        // A top-level (non-indented) statement ends the class.
        if (!lines[li].empty() && !std::isspace(static_cast<unsigned char>(lines[li][0]))) {
            flushCur();
            inClass = false;
            continue;
        }

        if (t.rfind("def ", 0) == 0) {
            inHeader = false;
            checkedDoc = true;
        }

        if (inHeader && !checkedDoc) {
            checkedDoc = true;
            if (t[0] == '"' || t[0] == '\'') {
                std::string doc;
                if (t.size() >= 6 && (t.rfind("\"\"\"", 0) == 0 || t.rfind("'''", 0) == 0)) {
                    const std::string delim = t.substr(0, 3);
                    size_t endq = t.find(delim, 3);
                    if (endq != std::string::npos) {
                        doc = t.substr(3, endq - 3);
                    } else {
                        doc = t.substr(3);
                        while (li + 1 < lines.size()) {
                            ++li;
                            size_t e2 = lines[li].find(delim);
                            if (e2 != std::string::npos) {
                                doc += " " + trimStr(lines[li].substr(0, e2));
                                break;
                            }
                            doc += " " + trimStr(lines[li]);
                        }
                    }
                    cur.description = trimStr(doc);
                    continue;
                }
                if (extractQuotedVal(t, 0, doc)) {
                    cur.description = doc;
                    continue;
                }
            }
        }

        if (inHeader) {
            const size_t eq = t.find('=');
            if (eq != std::string::npos) {
                const std::string key = toLowerStr(trimStr(t.substr(0, eq)));
                const std::string rhs = trimStr(t.substr(eq + 1));
                if (key == "name") {
                    extractQuotedVal(rhs, 0, cur.name);
                } else if (key == "preview") {
                    extractQuotedVal(rhs, 0, cur.preview);
                } else if (key == "in_list") {
                    if (toLowerStr(rhs).find("false") != std::string::npos || rhs == "0") cur.inList = false;
                } else if (key == "game_types") {
                    size_t pos = 0;
                    std::string tok;
                    while (extractQuotedVal(rhs, pos, tok, &pos)) {
                        cur.gameTypes.insert(toLowerStr(trimStr(tok)));
                    }
                }
            }
        }

        // Match Arenas/.../*.gmf anywhere inside the class (typically inside __init__).
        const std::string tLow = normSlash(toLowerStr(t));
        const size_t gPos = tLow.find(".gmf");
        if (gPos != std::string::npos && cur.gmfRelLow.empty()) {
            // Walk backward to opening quote.
            size_t q = tLow.rfind('"', gPos);
            if (q == std::string::npos) q = tLow.rfind('\'', gPos);
            if (q != std::string::npos && gPos + 4 > q + 1) {
                std::string gpath = tLow.substr(q + 1, gPos + 4 - (q + 1));
                if (gpath.rfind("arenas/", 0) == 0) gpath = gpath.substr(7);
                cur.gmfRelLow = std::move(gpath);
            }
        }
    }
    flushCur();
}

}  // namespace detail

inline std::vector<ArenaEntry> scanArenaEntries(const std::string& arenaPath, const std::string& assets) {
    namespace fs = std::filesystem;
    std::vector<ArenaEntry> out;
    std::error_code ec;
    fs::path root = fs::path(assets) / "Arenas";
    if (!fs::exists(root, ec) && !arenaPath.empty() && arenaPath != "none")
        root = fs::path(arenaPath).parent_path().parent_path();
    if (!fs::exists(root, ec)) return out;

    // 1. Parse Python arena definitions for display names, descriptions, previews, and game types.
    std::vector<detail::PyArenaMeta> pyMetas;
    for (const auto& entry : fs::directory_iterator(root, ec)) {
        if (!entry.is_regular_file(ec) || ec) continue;
        if (detail::toLowerStr(entry.path().extension().string()) == ".py") {
            detail::parseArenaPyFile(entry.path(), pyMetas);
        }
    }
    std::map<std::string, size_t> pyByRel;
    std::map<std::string, size_t> pyByFile;
    std::set<std::string> pyRegisteredDirs;
    auto regPyMeta = [&](size_t i) {
        if (pyMetas[i].gmfRelLow.empty()) return;
        pyByRel[pyMetas[i].gmfRelLow] = i;
        if (pyMetas[i].gmfRelLow.find('/') == std::string::npos) {
            pyByFile[fs::path(pyMetas[i].gmfRelLow).filename().string()] = i;
        }
        const std::string dirLow = detail::normSlash(detail::toLowerStr(
            fs::path(pyMetas[i].gmfRelLow).parent_path().generic_string()));
        if (!dirLow.empty()) pyRegisteredDirs.insert(dirLow);
    };
    for (size_t i = 0; i < pyMetas.size(); ++i) regPyMeta(i);

    // 2. Scan GMF arena files recursively.
    static const char* const kSkipDirs[] = {"backup", "barrels", "cinderblocks", "cones", "crates", "decals", "event_results", "particles", "ramps"};
    for (const auto& entry : fs::recursive_directory_iterator(root, ec)) {
        try {
            if (!entry.is_regular_file(ec) || ec) continue;
            const std::string fullPath = entry.path().string();
            const std::string fn = entry.path().filename().string();
            const std::string low = detail::toLowerStr(fn);
            if (low.size() < 4 || low.substr(low.size() - 4) != ".gmf") continue;
            if (low.size() >= 8 && low.substr(low.size() - 8) == "_txt.gmf") continue;
            const fs::path relPath = fs::relative(entry.path(), root, ec);
            if (ec) continue;
            bool skip = false;
            for (const auto& part : relPath.parent_path()) {
                const std::string partLow = detail::toLowerStr(part.string());
                for (const char* s : kSkipDirs) {
                    if (partLow == s) { skip = true; break; }
                }
                if (skip) break;
            }
            if (skip) continue;

            GmfModel m = loadGmfFile(fullPath);
            int starts = 0;
            bool gmfKingZone = false;
            for (const GmfObject& o : m.objects) {
                if (o.type == 21 && detail::toLowerStr(o.attachType) == "startpoint") ++starts;
                if (o.type == 2 && detail::toLowerStr(o.name).find("king") != std::string::npos) gmfKingZone = true;
            }
            if (starts < 2) continue;

            const std::string rel = detail::normSlash(relPath.generic_string());
            const std::string relLow = detail::toLowerStr(rel);
            const std::string stemLow = detail::toLowerStr(entry.path().stem().string());

            const detail::PyArenaMeta* meta = nullptr;
            if (auto it = pyByRel.find(relLow); it != pyByRel.end()) meta = &pyMetas[it->second];
            else if (auto it2 = pyByFile.find(low); it2 != pyByFile.end()) meta = &pyMetas[it2->second];

            // Skip unregistered backup/old .gmf files (e.g. DSLCaveArenaold.gmf) in folders already registered by a .py script.
            const std::string relDirLow = detail::normSlash(detail::toLowerStr(
                fs::path(relLow).parent_path().generic_string()));
            if (!meta && !relDirLow.empty() && pyRegisteredDirs.count(relDirLow) > 0) continue;

            ArenaEntry ae;
            ae.path = fullPath;
            ae.rel = rel;
            ae.stockSpawns = starts;

            ae.name = (meta && !meta->name.empty()) ? meta->name : entry.path().stem().string();
            ae.description = meta ? meta->description : "";

            // Preview image resolution: .py preview path first, then *preview* image in the arena folder.
            if (meta && !meta->preview.empty()) {
                const fs::path pv = root / detail::normSlash(meta->preview);
                if (fs::exists(pv, ec)) ae.previewPath = pv.string();
            }
            if (ae.previewPath.empty()) {
                for (const auto& sib : fs::directory_iterator(entry.path().parent_path(), ec)) {
                    if (!sib.is_regular_file(ec)) continue;
                    const std::string sLow = detail::toLowerStr(sib.path().filename().string());
                    if (sLow.find("preview") != std::string::npos &&
                        (sLow.size() >= 4 && (sLow.substr(sLow.size() - 4) == ".bmp" ||
                                              sLow.substr(sLow.size() - 4) == ".tga" ||
                                              sLow.substr(sLow.size() - 4) == ".png"))) {
                        ae.previewPath = sib.path().string();
                        break;
                    }
                }
            }

            const std::string nameLow = detail::toLowerStr(ae.name);
            const bool endsInTop = (stemLow.size() >= 3 && stemLow.substr(stemLow.size() - 3) == "top") ||
                                   (nameLow.size() >= 3 && nameLow.substr(nameLow.size() - 3) == "top");
            const bool hasPyTypes = meta && !meta->gameTypes.empty();
            const bool pyHasKoth = meta && meta->gameTypes.count("king of the hill") > 0;
            const bool pyHasTabletop = meta && meta->gameTypes.count("tabletop") > 0;
            const bool pyHasDm = meta && (meta->gameTypes.count("deathmatch") > 0 ||
                                          meta->gameTypes.count("battle royal") > 0 ||
                                          meta->gameTypes.count("team match") > 0);

            ae.hasKingZone = pyHasKoth || gmfKingZone;
            ae.isTabletop = pyHasTabletop || (!ae.hasKingZone && endsInTop);
            ae.isDeathmatch = pyHasDm || (!hasPyTypes && !ae.isTabletop && !ae.hasKingZone);
            out.push_back(std::move(ae));
        } catch (const std::exception&) {
            continue;
        } catch (...) {
            continue;
        }
    }

    std::sort(out.begin(), out.end(), [](const ArenaEntry& a, const ArenaEntry& b) {
        return detail::toLowerStr(a.name) < detail::toLowerStr(b.name);
    });
    return out;
}

inline bool matchesArenaSearch(const ArenaEntry& e, const std::string& query) {
    if (query.empty()) return true;
    std::string haystack = detail::toLowerStr(e.name);
    haystack.push_back(' ');
    haystack += detail::toLowerStr(e.rel);
    std::istringstream iss(detail::toLowerStr(query));
    std::string tok;
    while (iss >> tok) {
        if (haystack.find(tok) == std::string::npos) return false;
    }
    return true;
}

}  // namespace ra2
