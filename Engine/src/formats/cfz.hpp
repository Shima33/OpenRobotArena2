#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace ra2 {

struct CfzEntry {
    std::string name;                  // archive entry path (latin-1, typically backslash-separated)
    std::vector<std::uint8_t> data;    // decompressed payload
};

std::vector<CfzEntry> loadCfz(const std::vector<std::uint8_t>& bytes);
std::vector<CfzEntry> loadCfzFile(const std::string& path);
std::vector<std::string> loadCfzIndexNames(const std::filesystem::path& path);

}  // namespace ra2
