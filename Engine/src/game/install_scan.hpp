#pragma once
// Hardened, non-throwing Robot Arena 2 install-root discovery helpers.
// Safe against Windows junctions/reparse points, permission errors, and non-ACP Unicode folder names
// (including under MSVC /D_HAS_EXCEPTIONS=0 where std::filesystem::path::string() aborts on unmappable code points).
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace ra2 {

inline bool looksLikeGameRoot(const std::filesystem::path& d) {
    try {
        std::error_code ec;
        return std::filesystem::is_directory(d / "Components", ec) && !ec &&
               std::filesystem::is_directory(d / "AI", ec) && !ec &&
               std::filesystem::is_directory(d / "Arenas", ec) && !ec;
    } catch (...) {
        return false;
    }
}

inline void appendUtf8Codepoint(std::string& out, uint32_t cp) {
    if (cp <= 0x7Fu) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFu) {
        out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0xFFFFu) {
        out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0x10FFFFu) {
        out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else {
        out.push_back('?');
    }
}

// Converts a filesystem::path to UTF-8 without invoking MSVC's throwing/aborting ANSI path::string().
inline std::string safePathToString(const std::filesystem::path& p) {
#ifdef _WIN32
    const std::wstring& ws = p.native();
    std::string out;
    out.reserve(ws.size());
    for (size_t i = 0; i < ws.size(); ++i) {
        uint32_t cp = static_cast<uint16_t>(ws[i]);
        if (cp >= 0xD800u && cp <= 0xDBFFu && i + 1 < ws.size()) {
            const uint32_t low = static_cast<uint16_t>(ws[i + 1]);
            if (low >= 0xDC00u && low <= 0xDFFFu) {
                cp = 0x10000u + (((cp - 0xD800u) << 10) | (low - 0xDC00u));
                ++i;
            }
        }
        appendUtf8Codepoint(out, cp);
    }
    return out;
#else
    return p.string();
#endif
}

inline std::filesystem::path stripTrailingSeparator(std::filesystem::path d) {
    while (!d.empty() && d.filename().empty() && d.has_parent_path() && d.parent_path() != d) {
        d = d.parent_path();
    }
    return d;
}

inline std::vector<std::filesystem::path> scanGameRootCandidates(
    const std::filesystem::path& exeDir,
    const std::filesystem::path& cwd,
    const std::vector<std::string>& savedPaths,
    std::vector<std::filesystem::path>* outAutoFound = nullptr) {
    std::vector<std::filesystem::path> out;
    auto addCandidate = [&](const std::filesystem::path& p) {
        try {
            if (p.empty()) return;
            if (!looksLikeGameRoot(p)) return;
            std::error_code e2;
            std::filesystem::path c = std::filesystem::weakly_canonical(p, e2);
            if (e2 || c.empty()) c = stripTrailingSeparator(p);
            for (const auto& existing : out) {
                std::error_code e3;
                if (existing == c || std::filesystem::equivalent(existing, c, e3)) return;
            }
            out.push_back(std::move(c));
        } catch (...) {
        }
    };

    auto sameDir = [](const std::filesystem::path& a, const std::filesystem::path& b) {
        std::error_code e;
        if (a == b) return true;
        return std::filesystem::equivalent(a, b, e) && !e;
    };

    auto isSkippableDirName = [](const std::filesystem::path& p) {
        std::string n = safePathToString(p.filename());
        for (char& c : n) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return n == "windows" || n == "programdata" || n == "appdata" ||
               n == "$recycle.bin" || n == "system volume information" ||
               n == ".git" || n == "node_modules";
    };

    std::vector<std::filesystem::path> starts;
    const std::filesystem::path exeStart = stripTrailingSeparator(exeDir);
    if (!exeStart.empty()) starts.push_back(exeStart);
    const std::filesystem::path cwdStart = stripTrailingSeparator(cwd);
    if (!cwdStart.empty() && (starts.empty() || !sameDir(starts[0], cwdStart))) {
        starts.push_back(cwdStart);
    }

    for (const auto& start : starts) {
        std::filesystem::path d = start;
        for (int up = 0; up < 6 && !d.empty(); ++up) {
            addCandidate(d);
            std::filesystem::path parent;
            try {
                parent = d.parent_path();
            } catch (...) {
                break;
            }
            if (parent == d) break;
            d = parent;
        }
    }

    const auto opts = std::filesystem::directory_options::skip_permission_denied;
    std::vector<std::filesystem::path> visitedParents;
    for (const auto& start : starts) {
        std::filesystem::path d = start;
        for (int up = 0; up < 4 && !d.empty(); ++up) {
            bool alreadyVisited = false;
            try {
                for (const auto& vp : visitedParents) {
                    if (sameDir(vp, d)) {
                        alreadyVisited = true;
                        break;
                    }
                }
            } catch (...) {
            }
            if (!alreadyVisited) {
                visitedParents.push_back(d);
                try {
                    std::error_code dirEc;
                    std::filesystem::directory_iterator it(d, opts, dirEc);
                    std::filesystem::directory_iterator end;
                    while (!dirEc && it != end) {
                        try {
                            std::error_code entEc;
                            if (it->is_symlink(entEc) && !entEc) {
                                it.increment(dirEc);
                                continue;
                            }
                            entEc.clear();
                            if (it->is_directory(entEc) && !entEc && !isSkippableDirName(it->path())) {
                                addCandidate(it->path());
                            }
                        } catch (...) {
                        }
                        it.increment(dirEc);
                    }
                } catch (...) {
                }
            }
            std::filesystem::path parent;
            try {
                parent = d.parent_path();
            } catch (...) {
                break;
            }
            if (parent == d) break;
            d = parent;
        }
    }

    if (outAutoFound) *outAutoFound = out;
    for (const std::string& s : savedPaths) {
        try {
            if (!s.empty()) addCandidate(std::filesystem::path(s));
        } catch (...) {
        }
    }
    return out;
}

}  // namespace ra2
