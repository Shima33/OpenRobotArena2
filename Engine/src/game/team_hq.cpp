#include "game/team_hq.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <unordered_set>

#include "formats/bot.hpp"

namespace ra2 {
namespace fs = std::filesystem;

namespace {

std::string lowerStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string trimCr(std::string s) {
    while (!s.empty() && (s.back() == '\r' || s.back() == '\n')) s.pop_back();
    return s;
}

std::string sanitizeTsvField(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '\t' || c == '\r' || c == '\n') out.push_back(' ');
        else out.push_back(c);
    }
    return out;
}

std::string sanitizeFilename(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '<' || c == '>' || c == ':' || c == '"' || c == '/' ||
            c == '\\' || c == '|' || c == '?' || c == '*' ||
            static_cast<unsigned char>(c) < 32) {
            out.push_back('_');
        } else {
            out.push_back(c);
        }
    }
    while (!out.empty() && (out.back() == ' ' || out.back() == '.')) out.pop_back();
    size_t start = 0;
    while (start < out.size() && out[start] == ' ') ++start;
    if (start > 0) out.erase(0, start);
    return out;
}

std::string logoBasename(const std::string& p) {
    std::string norm = p;
    for (char& c : norm) if (c == '\\') c = '/';
    return fs::path(norm).filename().string();
}

bool isImageExt(const std::string& ext) {
    const std::string le = lowerStr(ext);
    return le == ".bmp" || le == ".tga" || le == ".png";
}

}  // namespace

fs::path TeamHqStore::installStoreDir(const fs::path& exeDir, const fs::path& assetsRoot) {
    if (assetsRoot.empty()) return exeDir / "OpenRA2_Teams";
    std::error_code ec;
    fs::path norm = fs::weakly_canonical(assetsRoot, ec);
    if (ec) norm = assetsRoot;
    std::string normStr = norm.generic_string();
    while (normStr.size() > 1 && normStr.back() == '/') normStr.pop_back();
    const std::string key = lowerStr(normStr);
    std::uint32_t h = 2166136261u;
    for (unsigned char c : key) {
        h ^= c;
        h *= 16777619u;
    }
    std::string label = sanitizeFilename(fs::path(normStr).filename().string());
    if (label.empty()) label = "install";
    for (char& c : label) {
        if (c == ' ') c = '_';
    }
    char hex[9];
    std::snprintf(hex, sizeof(hex), "%08x", h);
    return exeDir / "OpenRA2_Teams" / (label + "_" + hex);
}

bool TeamHqStore::init(const fs::path& bespokeRoot, const fs::path& assetsRoot) {
    root_ = bespokeRoot;
    teams_.clear();
    std::error_code ec;
    fs::create_directories(root_, ec);
    const fs::path tsvPath = root_ / "teams.tsv";
    if (!fs::is_regular_file(tsvPath, ec)) {
        seedFromStock(assetsRoot);
        if (teams_.empty()) {
            PlayerTeam t;
            t.id = 0;
            t.name = "The Rookies";
            t.motto = "Just getting started...";
            t.logoFile = "orange_skull.bmp";
            teams_.push_back(std::move(t));
            fs::create_directories(root_ / "Team0", ec);
        }
        save();
    } else {
        loadTsv();
    }
    refreshAllSlotFlags();
    return true;
}

void TeamHqStore::seedFromStock(const fs::path& assetsRoot) {
    if (assetsRoot.empty()) return;
    const fs::path stockTeamsDir = assetsRoot / "Teams";
    const fs::path stockTxt = stockTeamsDir / "Teams.txt";
    std::error_code ec;
    if (!fs::is_regular_file(stockTxt, ec)) return;

    std::ifstream f(stockTxt, std::ios::binary);
    if (!f) return;
    std::vector<std::string> lines;
    std::string ln;
    while (std::getline(f, ln)) lines.push_back(trimCr(ln));
    if (lines.empty()) return;

    std::unordered_set<int> activeIds;
    {
        std::istringstream iss(lines[0]);
        int id = -1;
        while (iss >> id) {
            if (id >= 0 && id < 64) activeIds.insert(id);
        }
    }
    if (activeIds.empty()) return;

    // Parse each team record sequentially starting after the active-IDs header line.
    // Stock Teams.txt format per slot (0..15): name, motto, logo, "Robots: ...",
    // "Robot In Event: ...", 11 numeric/bool lines, trophyFlag ("true"/"false"),
    // optional trophy path, "true"/"false", lineup, nResults (+ nResults lines),
    // -1/prev, 15 scores, 0, kills, 0.
    size_t idx = 1;
    for (int teamId = 0; teamId < 64 && idx + 3 < lines.size(); ++teamId) {
        std::string name = lines[idx++];
        std::string motto = lines[idx++];
        std::string logo = lines[idx++];

        // Advance cleanly to the "Robots:" line in case of blank/extra padding lines.
        std::string robotsLine;
        while (idx < lines.size()) {
            if (lines[idx].rfind("Robots:", 0) == 0) {
                robotsLine = lines[idx++];
                break;
            }
            if (lines[idx].empty()) { ++idx; continue; }
            ++idx;
        }
        if (robotsLine.empty()) break;

        // Skip until "Robot In Event:" and then consume up to the start of the next team or EOF.
        int kills = 0;
        std::vector<std::string> block;
        while (idx < lines.size()) {
            // Look ahead: a new team block starts 3 lines before "Robots:"
            if (lines[idx].rfind("Robots:", 0) == 0 && block.size() >= 3) {
                // Pop the 3 header lines belonging to the next team.
                block.resize(block.size() - 3);
                idx -= 3;
                break;
            }
            block.push_back(lines[idx++]);
        }
        // In stock Teams.txt, the final 3 lines of each team record are: 0, kills, 0.
        if (block.size() >= 3) {
            kills = std::max(0, std::atoi(block[block.size() - 2].c_str()));
        }

        if (activeIds.count(teamId) == 0) continue;

        PlayerTeam t;
        t.id = teamId;
        t.name = name.empty() ? ("Team " + std::to_string(teamId)) : name;
        t.motto = motto;
        t.logoFile = logoBasename(logo);
        t.kills = kills;

        const fs::path srcDir = stockTeamsDir / ("Team" + std::to_string(teamId));
        const fs::path dstDir = root_ / ("Team" + std::to_string(teamId));
        fs::create_directories(dstDir, ec);
        for (int s = 0; s < 6; ++s) {
            const fs::path srcBot = srcDir / ("Bot" + std::to_string(s) + ".bot");
            if (fs::is_regular_file(srcBot, ec)) {
                fs::copy_file(srcBot, dstDir / ("Bot" + std::to_string(s) + ".bot"),
                              fs::copy_options::overwrite_existing, ec);
                t.hasSlot[s] = true;
            }
        }
        if (!t.logoFile.empty()) {
            const fs::path srcLogo = stockTeamsDir / t.logoFile;
            const fs::path dstLogo = root_ / t.logoFile;
            if (fs::is_regular_file(srcLogo, ec) && !fs::exists(dstLogo, ec)) {
                fs::copy_file(srcLogo, dstLogo, fs::copy_options::none, ec);
                ec.clear();
            }
        }
        teams_.push_back(std::move(t));
    }
}

bool TeamHqStore::loadTsv() {
    teams_.clear();
    const fs::path tsvPath = root_ / "teams.tsv";
    std::ifstream f(tsvPath);
    if (!f) return false;
    std::string line;
    if (!std::getline(f, line)) return false;
    line = trimCr(line);
    if (line.rfind("ORA2_TEAMS_V1", 0) != 0) return false;
    while (std::getline(f, line)) {
        line = trimCr(line);
        if (line.empty()) continue;
        std::istringstream iss(line);
        std::string idStr, name, motto, logoFile, killsStr;
        if (!std::getline(iss, idStr, '\t') ||
            !std::getline(iss, name, '\t') ||
            !std::getline(iss, motto, '\t') ||
            !std::getline(iss, logoFile, '\t')) {
            continue;
        }
        std::getline(iss, killsStr, '\t');
        PlayerTeam t;
        t.id = std::atoi(idStr.c_str());
        t.name = name;
        t.motto = motto;
        t.logoFile = logoBasename(logoFile);
        t.kills = std::max(0, std::atoi(killsStr.c_str()));
        teams_.push_back(std::move(t));
    }
    return true;
}

bool TeamHqStore::save() const {
    std::error_code ec;
    fs::create_directories(root_, ec);
    const fs::path tsvPath = root_ / "teams.tsv";
    const fs::path tmpPath = root_ / "teams.tsv.tmp";
    {
        std::ofstream f(tmpPath, std::ios::trunc);
        if (!f) return false;
        f << "ORA2_TEAMS_V1\n";
        for (const PlayerTeam& t : teams_) {
            f << t.id << '\t'
              << sanitizeTsvField(t.name) << '\t'
              << sanitizeTsvField(t.motto) << '\t'
              << sanitizeTsvField(logoBasename(t.logoFile)) << '\t'
              << t.kills << '\n';
        }
        if (!f.good()) {
            f.close();
            fs::remove(tmpPath, ec);
            return false;
        }
    }
    fs::rename(tmpPath, tsvPath, ec);
    if (ec) {
        ec.clear();
        fs::remove(tsvPath, ec);
        ec.clear();
        fs::rename(tmpPath, tsvPath, ec);
        if (ec) {
            fs::remove(tmpPath, ec);
            return false;
        }
    }
    return true;
}

std::vector<TeamLogoEntry> TeamHqStore::scanLogos(const fs::path& bespokeRoot, const fs::path& assetsRoot) {
    std::vector<TeamLogoEntry> out;
    std::unordered_set<std::string> seen;
    auto scanDir = [&](const fs::path& dir) {
        std::error_code ec;
        if (dir.empty() || !fs::is_directory(dir, ec)) return;
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const fs::path p = entry.path();
            if (!isImageExt(p.extension().string())) continue;
            const std::string fn = p.filename().string();
            const std::string key = lowerStr(fn);
            if (seen.insert(key).second) {
                out.push_back({fn, p.string()});
            }
        }
    };
    scanDir(bespokeRoot);
    if (!assetsRoot.empty()) scanDir(assetsRoot / "Teams");
    std::sort(out.begin(), out.end(), [](const TeamLogoEntry& a, const TeamLogoEntry& b) {
        return lowerStr(a.filename) < lowerStr(b.filename);
    });
    return out;
}

std::string TeamHqStore::resolveLogoPath(const std::string& logoFile, const fs::path& assetsRoot) const {
    if (logoFile.empty()) return {};
    const std::string base = logoBasename(logoFile);
    std::error_code ec;
    const fs::path c1 = root_ / base;
    if (fs::is_regular_file(c1, ec)) return c1.string();
    if (!assetsRoot.empty()) {
        const fs::path c2 = assetsRoot / "Teams" / base;
        if (fs::is_regular_file(c2, ec)) return c2.string();
        const fs::path c3 = assetsRoot / logoFile;
        if (fs::is_regular_file(c3, ec)) return c3.string();
    }
    return {};
}

int TeamHqStore::createTeam(const std::string& name, const std::string& motto, const std::string& logoFile) {
    int nextId = 0;
    for (const PlayerTeam& t : teams_) {
        if (t.id >= nextId) nextId = t.id + 1;
    }
    PlayerTeam t;
    t.id = nextId;
    t.name = name.empty() ? ("Team " + std::to_string(nextId)) : name;
    if (static_cast<int>(t.name.size()) > kMaxTeamNameLen) t.name.resize(kMaxTeamNameLen);
    t.motto = motto;
    if (static_cast<int>(t.motto.size()) > kMaxTeamMottoLen) t.motto.resize(kMaxTeamMottoLen);
    t.logoFile = logoBasename(logoFile);
    std::error_code ec;
    fs::create_directories(root_ / ("Team" + std::to_string(nextId)), ec);
    teams_.push_back(std::move(t));
    save();
    return static_cast<int>(teams_.size()) - 1;
}

bool TeamHqStore::editTeam(int teamIdx, const std::string& name, const std::string& motto, const std::string& logoFile) {
    if (teamIdx < 0 || teamIdx >= static_cast<int>(teams_.size())) return false;
    PlayerTeam& t = teams_[teamIdx];
    t.name = name.empty() ? t.name : name;
    if (static_cast<int>(t.name.size()) > kMaxTeamNameLen) t.name.resize(kMaxTeamNameLen);
    t.motto = motto;
    if (static_cast<int>(t.motto.size()) > kMaxTeamMottoLen) t.motto.resize(kMaxTeamMottoLen);
    t.logoFile = logoBasename(logoFile);
    return save();
}

bool TeamHqStore::deleteTeam(int teamIdx) {
    if (teamIdx < 0 || teamIdx >= static_cast<int>(teams_.size())) return false;
    const int id = teams_[teamIdx].id;
    std::error_code ec;
    fs::remove_all(root_ / ("Team" + std::to_string(id)), ec);
    teams_.erase(teams_.begin() + teamIdx);
    return save();
}

fs::path TeamHqStore::botSlotPath(int teamIdx, int slot) const {
    if (teamIdx < 0 || teamIdx >= static_cast<int>(teams_.size()) || slot < 0 || slot >= 6) return {};
    return root_ / ("Team" + std::to_string(teams_[teamIdx].id)) / ("Bot" + std::to_string(slot) + ".bot");
}

bool TeamHqStore::ensureBlankBotInSlot(int teamIdx, int slot) {
    const fs::path p = botSlotPath(teamIdx, slot);
    if (p.empty()) return false;
    std::error_code ec;
    if (!fs::is_regular_file(p, ec)) {
        if (!writeBlankBotFile(p.string(), "")) return false;
    }
    teams_[teamIdx].hasSlot[slot] = true;
    return true;
}

bool TeamHqStore::importBotToSlot(int teamIdx, int slot, const fs::path& srcBotPath) {
    const fs::path dst = botSlotPath(teamIdx, slot);
    if (dst.empty()) return false;
    try {
        (void)loadBotFile(srcBotPath.string());
    } catch (const std::exception&) {
        return false;
    }
    std::error_code ec;
    fs::create_directories(dst.parent_path(), ec);
    fs::copy_file(srcBotPath, dst, fs::copy_options::overwrite_existing, ec);
    if (ec) return false;
    teams_[teamIdx].hasSlot[slot] = true;
    return true;
}

bool TeamHqStore::exportBotFromSlot(int teamIdx, int slot, const fs::path& exportDir, fs::path& outPath) const {
    const fs::path src = botSlotPath(teamIdx, slot);
    std::error_code ec;
    if (src.empty() || !fs::is_regular_file(src, ec)) return false;
    std::string safeName;
    try {
        const Bot b = loadBotFile(src.string());
        safeName = sanitizeFilename(b.name);
    } catch (const std::exception&) {
    }
    if (safeName.empty()) {
        safeName = "Team" + std::to_string(teams_[teamIdx].id) + "_Bot" + std::to_string(slot);
    }
    fs::create_directories(exportDir, ec);
    outPath = exportDir / (safeName + ".bot");
    fs::copy_file(src, outPath, fs::copy_options::overwrite_existing, ec);
    return !ec;
}

bool TeamHqStore::scrapBotSlot(int teamIdx, int slot) {
    const fs::path p = botSlotPath(teamIdx, slot);
    if (p.empty()) return false;
    std::error_code ec;
    if (fs::exists(p, ec)) fs::remove(p, ec);
    if (ec) return false;
    teams_[teamIdx].hasSlot[slot] = false;
    return true;
}

void TeamHqStore::refreshSlotFlags(int teamIdx) {
    if (teamIdx < 0 || teamIdx >= static_cast<int>(teams_.size())) return;
    std::error_code ec;
    for (int s = 0; s < 6; ++s) {
        teams_[teamIdx].hasSlot[s] = fs::is_regular_file(botSlotPath(teamIdx, s), ec);
    }
}

void TeamHqStore::refreshAllSlotFlags() {
    for (size_t i = 0; i < teams_.size(); ++i) refreshSlotFlags(static_cast<int>(i));
}

}  // namespace ra2
