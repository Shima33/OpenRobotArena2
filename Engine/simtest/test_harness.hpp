#pragma once

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

#include "formats/bot.hpp"

namespace ra2::test {

// Implemented in jolt_smoke.cpp so <windows.h> macros (e.g. `near`/`far`) never leak into test files.
std::filesystem::path platformExeDir();
unsigned long platformPid();

enum class TestFlag {
    Unit,
    StockAssets,
    ModAssets,
};

inline const char* testFlagLabel(TestFlag f) {
    switch (f) {
        case TestFlag::Unit: return "unit";
        case TestFlag::StockAssets: return "stock";
        case TestFlag::ModAssets: return "mod";
    }
    return "unit";
}

inline std::string toLowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

inline bool iequals(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

struct AssetEnv {
    std::filesystem::path repoRoot;
    std::filesystem::path stockRoot;
    std::filesystem::path decompRoot;
    std::filesystem::path dslRoot;
    std::filesystem::path starcoreRoot;

    bool hasStock() const {
        std::error_code ec;
        return !stockRoot.empty() && std::filesystem::is_directory(stockRoot, ec) &&
               std::filesystem::is_regular_file(stockRoot / "Components.cfz", ec);
    }

    bool hasDecomp() const {
        std::error_code ec;
        return !decompRoot.empty() && std::filesystem::is_directory(decompRoot, ec) &&
               std::filesystem::is_directory(decompRoot / "Arenas", ec);
    }

    bool hasDsl() const {
        std::error_code ec;
        return !dslRoot.empty() && std::filesystem::is_directory(dslRoot, ec);
    }

    bool hasStarcore() const {
        std::error_code ec;
        return !starcoreRoot.empty() && std::filesystem::is_directory(starcoreRoot, ec);
    }

    std::filesystem::path decompOrStockRoot() const {
        if (hasDecomp()) return decompRoot;
        if (hasStock()) return stockRoot;
        return {};
    }

    std::filesystem::path stockOrDecompFile(const std::filesystem::path& rel) const {
        std::error_code ec;
        if (!stockRoot.empty() && std::filesystem::exists(stockRoot / rel, ec)) return stockRoot / rel;
        if (!decompRoot.empty() && std::filesystem::exists(decompRoot / rel, ec)) return decompRoot / rel;
        return {};
    }

    std::filesystem::path findImmutableStockBotWithThumb() const {
        namespace fs = std::filesystem;
        std::error_code ec;
        if (!hasStock()) return {};

        auto checkBot = [&](const fs::path& p) -> bool {
            if (!fs::is_regular_file(p, ec)) return false;
            std::string name;
            int cls = -1;
            std::vector<uint8_t> thumb;
            return ra2::loadBotHeaderAndThumb(p.string(), name, cls, thumb) &&
                   thumb.size() == 18u + 128u * 128u * 4u;
        };

        // 1. Read-only shipped AI teams: AI/Team*/Bot*.bot
        const fs::path aiDir = stockRoot / "AI";
        if (fs::is_directory(aiDir, ec)) {
            std::vector<fs::path> teams;
            for (const auto& entry : fs::directory_iterator(aiDir, ec)) {
                if (entry.is_directory(ec)) teams.push_back(entry.path());
            }
            std::sort(teams.begin(), teams.end());
            for (const auto& tDir : teams) {
                std::vector<fs::path> bots;
                for (const auto& bEntry : fs::directory_iterator(tDir, ec)) {
                    if (bEntry.is_regular_file(ec) &&
                        iequals(bEntry.path().extension().string(), ".bot")) {
                        bots.push_back(bEntry.path());
                    }
                }
                std::sort(bots.begin(), bots.end());
                for (const auto& bp : bots) {
                    if (checkBot(bp)) return bp;
                }
            }
        }

        // 2. Fallback: read-only shipped Robot Designs/*.bot
        const fs::path designsDir = stockRoot / "Robot Designs";
        if (fs::is_directory(designsDir, ec)) {
            std::vector<fs::path> bots;
            for (const auto& bEntry : fs::directory_iterator(designsDir, ec)) {
                if (bEntry.is_regular_file(ec) &&
                    iequals(bEntry.path().extension().string(), ".bot")) {
                    bots.push_back(bEntry.path());
                }
            }
            std::sort(bots.begin(), bots.end());
            for (const auto& bp : bots) {
                if (checkBot(bp)) return bp;
            }
        }
        return {};
    }

    static bool looksLikeRepoRoot(const std::filesystem::path& p) {
        std::error_code ec;
        if (p.empty() || !std::filesystem::is_directory(p, ec)) return false;
        return std::filesystem::is_directory(p / "Robot Arena 2 v1.4 2022 - Stock", ec) ||
               std::filesystem::is_directory(p / "Robot Arena 2 Decompiled", ec);
    }

    static std::filesystem::path exeDir() {
        const auto d = platformExeDir();
        if (!d.empty()) return d;
        std::error_code ec;
        return std::filesystem::current_path(ec);
    }

    static AssetEnv discover(const std::filesystem::path& explicitRoot = {}) {
        namespace fs = std::filesystem;
        std::error_code ec;
        AssetEnv env;

        auto assignFromRepo = [&](const fs::path& root) {
            env.repoRoot = fs::weakly_canonical(root, ec);
            if (env.repoRoot.empty()) env.repoRoot = root;
            env.stockRoot = env.repoRoot / "Robot Arena 2 v1.4 2022 - Stock";
            env.decompRoot = env.repoRoot / "Robot Arena 2 Decompiled";
            env.dslRoot = env.repoRoot / "DSL 2.1";
            env.starcoreRoot = env.repoRoot / "Robot Arena 2 v1.4 - Starcore";
        };

        auto searchUpFrom = [&](fs::path start) -> fs::path {
            for (int depth = 0; depth < 12 && !start.empty(); ++depth) {
                if (looksLikeRepoRoot(start)) return start;
                const fs::path parent = start.parent_path();
                if (parent == start) break;
                start = parent;
            }
            return {};
        };

        if (!explicitRoot.empty()) {
            if (looksLikeRepoRoot(explicitRoot)) {
                assignFromRepo(explicitRoot);
                return env;
            }
            // Also allow pointing directly at the stock install folder.
            if (fs::is_regular_file(explicitRoot / "Components.cfz", ec)) {
                env.stockRoot = explicitRoot;
                const fs::path found = searchUpFrom(explicitRoot.parent_path());
                if (!found.empty()) {
                    env.repoRoot = found;
                    env.decompRoot = found / "Robot Arena 2 Decompiled";
                    env.dslRoot = found / "DSL 2.1";
                    env.starcoreRoot = found / "Robot Arena 2 v1.4 - Starcore";
                }
                return env;
            }
            assignFromRepo(explicitRoot);
            return env;
        }

        if (const char* envVar = std::getenv("RA2_ASSETS_ROOT"); envVar && envVar[0] != '\0') {
            const fs::path p(envVar);
            if (looksLikeRepoRoot(p)) {
                assignFromRepo(p);
                return env;
            }
            if (fs::is_regular_file(p / "Components.cfz", ec)) {
                env.stockRoot = p;
                const fs::path found = searchUpFrom(p.parent_path());
                if (!found.empty()) {
                    env.repoRoot = found;
                    env.decompRoot = found / "Robot Arena 2 Decompiled";
                    env.dslRoot = found / "DSL 2.1";
                    env.starcoreRoot = found / "Robot Arena 2 v1.4 - Starcore";
                }
                return env;
            }
        }

        fs::path found = searchUpFrom(exeDir());
        if (found.empty()) found = searchUpFrom(fs::current_path(ec));
        if (!found.empty()) assignFromRepo(found);
        return env;
    }
};

class ScopedTempDir {
public:
    explicit ScopedTempDir(const std::string& tag = "tmp") {
        static std::atomic<uint64_t> s_seq{0};
        namespace fs = std::filesystem;
        std::error_code ec;
        const unsigned long pid = platformPid();
        const uint64_t id = ++s_seq;
        path_ = fs::temp_directory_path(ec) / ("ra2_test_" + std::to_string(pid) + "_" + std::to_string(id) + "_" + tag);
        fs::remove_all(path_, ec);
        fs::create_directories(path_, ec);
    }

    ~ScopedTempDir() {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
    }

    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;

    const std::filesystem::path& path() const { return path_; }
    std::filesystem::path operator/(const std::filesystem::path& rel) const { return path_ / rel; }

private:
    std::filesystem::path path_;
};

struct TestContext {
    const AssetEnv& env;
    bool verbose = false;
    bool skipped = false;
    std::string skipReason;
    std::vector<std::string> failures;
    std::string note;

    void addFailure(const char* file, int line, const std::string& expr, const std::string& detail = {}) {
        std::ostringstream oss;
        const std::string base = std::filesystem::path(file).filename().string();
        oss << base << ":" << line << ": " << expr;
        if (!detail.empty()) oss << " (" << detail << ")";
        failures.push_back(oss.str());
    }

    void skip(std::string reason) {
        skipped = true;
        skipReason = std::move(reason);
    }

    void setNote(std::string text) {
        note = std::move(text);
    }

    bool ok() const { return failures.empty(); }
};

using TestFn = void (*)(TestContext&);

struct TestCase {
    std::string category;
    std::string name;
    std::string fullName;
    TestFlag flag;
    TestFn fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> s_tests;
    return s_tests;
}

struct TestRegistrar {
    TestRegistrar(const char* category, const char* name, TestFlag flag, TestFn fn) {
        TestCase tc;
        tc.category = category;
        tc.name = name;
        tc.fullName = std::string(category) + "/" + name;
        tc.flag = flag;
        tc.fn = fn;
        registry().push_back(std::move(tc));
    }
};

template <typename T>
inline std::string formatValue(const T& v) {
    std::ostringstream oss;
    oss << v;
    return oss.str();
}

inline std::string formatValue(bool v) { return v ? "true" : "false"; }
inline std::string formatValue(const std::string& v) { return "\"" + v + "\""; }
inline std::string formatValue(const char* v) { return v ? std::string("\"") + v + "\"" : "(null)"; }
inline std::string formatValue(const std::filesystem::path& v) { return "\"" + v.string() + "\""; }

inline std::string fmtNote(const char* fmt, ...) {
    char buf[512];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    return std::string(buf);
}

}  // namespace ra2::test

#define RA2_TEST_CONCAT_IMPL(a, b) a##b
#define RA2_TEST_CONCAT(a, b) RA2_TEST_CONCAT_IMPL(a, b)

#define RA2_TEST(category, name, flag)                                                                     \
    static void RA2_TEST_CONCAT(ra2_test_fn_, __LINE__)(::ra2::test::TestContext & ctx);                   \
    static ::ra2::test::TestRegistrar RA2_TEST_CONCAT(ra2_test_reg_, __LINE__)(                            \
        #category, #name, ::ra2::test::TestFlag::flag, &RA2_TEST_CONCAT(ra2_test_fn_, __LINE__));          \
    static void RA2_TEST_CONCAT(ra2_test_fn_, __LINE__)(::ra2::test::TestContext & ctx)

#define RA2_SKIP_IF(cond, reason)                                                                          \
    do {                                                                                                   \
        if (cond) {                                                                                        \
            ctx.skip(reason);                                                                              \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK(cond)                                                                                    \
    do {                                                                                                   \
        if (!(cond)) {                                                                                     \
            ctx.addFailure(__FILE__, __LINE__, #cond);                                                     \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_MSG(cond, msg)                                                                           \
    do {                                                                                                   \
        if (!(cond)) {                                                                                     \
            std::ostringstream _ra2_m;                                                                     \
            _ra2_m << msg;                                                                                 \
            ctx.addFailure(__FILE__, __LINE__, #cond, _ra2_m.str());                                       \
        }                                                                                                  \
    } while (0)

#define RA2_REQUIRE(cond)                                                                                  \
    do {                                                                                                   \
        if (!(cond)) {                                                                                     \
            ctx.addFailure(__FILE__, __LINE__, #cond);                                                     \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_REQUIRE_MSG(cond, msg)                                                                         \
    do {                                                                                                   \
        if (!(cond)) {                                                                                     \
            std::ostringstream _ra2_m;                                                                     \
            _ra2_m << msg;                                                                                 \
            ctx.addFailure(__FILE__, __LINE__, #cond, _ra2_m.str());                                       \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_EQ(actual, expected)                                                                     \
    do {                                                                                                   \
        const auto _ra2_a = (actual);                                                                      \
        const auto _ra2_e = (expected);                                                                    \
        if (!(_ra2_a == _ra2_e)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #actual " == " #expected,                                   \
                           "actual=" + ::ra2::test::formatValue(_ra2_a) +                                  \
                               " expected=" + ::ra2::test::formatValue(_ra2_e));                           \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_NE(actual, expected)                                                                     \
    do {                                                                                                   \
        const auto _ra2_a = (actual);                                                                      \
        const auto _ra2_e = (expected);                                                                    \
        if (!(_ra2_a != _ra2_e)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #actual " != " #expected,                                   \
                           "both=" + ::ra2::test::formatValue(_ra2_a));                                    \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_NEAR(actual, expected, tol)                                                              \
    do {                                                                                                   \
        const double _ra2_a = static_cast<double>(actual);                                                 \
        const double _ra2_e = static_cast<double>(expected);                                               \
        const double _ra2_t = static_cast<double>(tol);                                                    \
        const double _ra2_d = std::fabs(_ra2_a - _ra2_e);                                                  \
        if (!(_ra2_d <= _ra2_t)) {                                                                         \
            std::ostringstream _ra2_m;                                                                     \
            _ra2_m << "actual=" << _ra2_a << " expected=" << _ra2_e << " diff=" << _ra2_d                  \
                   << " tol=" << _ra2_t;                                                                   \
            ctx.addFailure(__FILE__, __LINE__, "|" #actual " - " #expected "| <= " #tol, _ra2_m.str());    \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_CMP(a, op, b)                                                                            \
    do {                                                                                                   \
        const auto _ra2_a = (a);                                                                           \
        const auto _ra2_b = (b);                                                                           \
        if (!(_ra2_a op _ra2_b)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #a " " #op " " #b,                                          \
                           "lhs=" + ::ra2::test::formatValue(_ra2_a) +                                     \
                               " rhs=" + ::ra2::test::formatValue(_ra2_b));                                \
        }                                                                                                  \
    } while (0)

#define RA2_CHECK_GT(a, b) RA2_CHECK_CMP(a, >, b)
#define RA2_CHECK_GE(a, b) RA2_CHECK_CMP(a, >=, b)
#define RA2_CHECK_LT(a, b) RA2_CHECK_CMP(a, <, b)
#define RA2_CHECK_LE(a, b) RA2_CHECK_CMP(a, <=, b)

#define RA2_REQUIRE_EQ(actual, expected)                                                                   \
    do {                                                                                                   \
        const auto _ra2_a = (actual);                                                                      \
        const auto _ra2_e = (expected);                                                                    \
        if (!(_ra2_a == _ra2_e)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #actual " == " #expected,                                   \
                           "actual=" + ::ra2::test::formatValue(_ra2_a) +                                  \
                               " expected=" + ::ra2::test::formatValue(_ra2_e));                           \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_REQUIRE_NE(actual, expected)                                                                   \
    do {                                                                                                   \
        const auto _ra2_a = (actual);                                                                      \
        const auto _ra2_e = (expected);                                                                    \
        if (!(_ra2_a != _ra2_e)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #actual " != " #expected,                                   \
                           "both=" + ::ra2::test::formatValue(_ra2_a));                                    \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_REQUIRE_CMP(a, op, b)                                                                          \
    do {                                                                                                   \
        const auto _ra2_a = (a);                                                                           \
        const auto _ra2_b = (b);                                                                           \
        if (!(_ra2_a op _ra2_b)) {                                                                         \
            ctx.addFailure(__FILE__, __LINE__, #a " " #op " " #b,                                          \
                           "lhs=" + ::ra2::test::formatValue(_ra2_a) +                                     \
                               " rhs=" + ::ra2::test::formatValue(_ra2_b));                                \
            return;                                                                                        \
        }                                                                                                  \
    } while (0)

#define RA2_REQUIRE_GT(a, b) RA2_REQUIRE_CMP(a, >, b)
#define RA2_REQUIRE_GE(a, b) RA2_REQUIRE_CMP(a, >=, b)
#define RA2_REQUIRE_LT(a, b) RA2_REQUIRE_CMP(a, <, b)
#define RA2_REQUIRE_LE(a, b) RA2_REQUIRE_CMP(a, <=, b)
