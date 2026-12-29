#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace ra2 {

// Based on Starcore max lengths (name: 23 "SECOM Security Services", motto: 71) rounded up to nearest 10.
inline constexpr int kMaxTeamNameLen = 30;
inline constexpr int kMaxTeamMottoLen = 80;

struct TeamLogoEntry {
    std::string filename;
    std::string fullPath;
};

struct PlayerTeam {
    int id = 0;
    std::string name;
    std::string motto;
    std::string logoFile;
    int kills = 0;
    std::array<bool, 6> hasSlot{};
};

class TeamHqStore {
public:
    static std::filesystem::path installStoreDir(const std::filesystem::path& exeDir,
                                                 const std::filesystem::path& assetsRoot);

    bool init(const std::filesystem::path& bespokeRoot, const std::filesystem::path& assetsRoot);

    const std::filesystem::path& root() const { return root_; }
    const std::vector<PlayerTeam>& teams() const { return teams_; }
    std::vector<PlayerTeam>& teams() { return teams_; }

    static std::vector<TeamLogoEntry> scanLogos(const std::filesystem::path& bespokeRoot,
                                                const std::filesystem::path& assetsRoot);
    std::string resolveLogoPath(const std::string& logoFile, const std::filesystem::path& assetsRoot) const;

    int createTeam(const std::string& name, const std::string& motto, const std::string& logoFile);
    bool editTeam(int teamIdx, const std::string& name, const std::string& motto, const std::string& logoFile);
    bool deleteTeam(int teamIdx);

    std::filesystem::path botSlotPath(int teamIdx, int slot) const;
    bool ensureBlankBotInSlot(int teamIdx, int slot);
    bool importBotToSlot(int teamIdx, int slot, const std::filesystem::path& srcBotPath);
    bool exportBotFromSlot(int teamIdx, int slot, const std::filesystem::path& exportDir,
                           std::filesystem::path& outPath) const;
    bool scrapBotSlot(int teamIdx, int slot);
    void refreshSlotFlags(int teamIdx);

    bool save() const;

private:
    bool loadTsv();
    void seedFromStock(const std::filesystem::path& assetsRoot);
    void refreshAllSlotFlags();

    std::filesystem::path root_;
    std::vector<PlayerTeam> teams_;
};

}  // namespace ra2
