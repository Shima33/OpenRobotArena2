// OpenRobotArena2 headless test suite & debugger (CLI runner).
// Tests are registered in simtest/tests/test_*.cpp via RA2_TEST(category, name, flag).
#include "test_harness.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

namespace ra2::test {

std::filesystem::path platformExeDir() {
#ifdef _WIN32
    char buf[MAX_PATH * 4]{};
    const DWORD len = GetModuleFileNameA(nullptr, buf, static_cast<DWORD>(sizeof(buf) - 1));
    if (len > 0) return std::filesystem::path(buf).parent_path();
#endif
    return {};
}

unsigned long platformPid() {
#ifdef _WIN32
    return static_cast<unsigned long>(GetCurrentProcessId());
#else
    return 0ul;
#endif
}

}  // namespace ra2::test

namespace {

void printUsage(const char* argv0) {
    std::printf(
        "Usage: %s [options]\n"
        "  --list                 List all registered tests and exit\n"
        "  --filter <substr>      Run tests matching substring (case-insensitive, repeatable)\n"
        "  --unit-only            Run only self-contained unit tests (no external assets)\n"
        "  --fail-fast            Stop on first failing test\n"
        "  -v, --verbose          Print discovered asset roots and per-test diagnostic notes\n"
        "  --assets-root <path>   Override auto-discovered repo/stock asset root\n"
        "  --no-pause             Do not wait for Enter when double-clicked on Windows\n"
        "  -h, --help             Show this help message\n",
        argv0 ? argv0 : "ra2_jolt_smoke");
}

void maybePause(bool noPause) {
#ifdef _WIN32
    if (noPause) return;
    DWORD pids[2];
    if (GetConsoleProcessList(pids, 2) == 1) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
#else
    (void)noPause;
#endif
}

}  // namespace

int main(int argc, char** argv) {
    bool listOnly = false;
    bool unitOnly = false;
    bool failFast = false;
    bool verbose = false;
    bool noPause = false;
    std::filesystem::path explicitRoot;
    std::vector<std::string> filters;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--list") {
            listOnly = true;
        } else if (arg == "--unit-only") {
            unitOnly = true;
        } else if (arg == "--fail-fast") {
            failFast = true;
        } else if (arg == "-v" || arg == "--verbose") {
            verbose = true;
        } else if (arg == "--no-pause") {
            noPause = true;
        } else if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--filter" && i + 1 < argc) {
            filters.push_back(ra2::test::toLowerAscii(argv[++i]));
        } else if (arg.rfind("--filter=", 0) == 0) {
            filters.push_back(ra2::test::toLowerAscii(arg.substr(9)));
        } else if (arg == "--assets-root" && i + 1 < argc) {
            explicitRoot = argv[++i];
        } else if (arg.rfind("--assets-root=", 0) == 0) {
            explicitRoot = arg.substr(14);
        } else {
            std::fprintf(stderr, "Unknown option: %s\n", arg.c_str());
            printUsage(argv[0]);
            return 2;
        }
    }

    auto& tests = ra2::test::registry();

    auto matches = [&](const ra2::test::TestCase& tc) -> bool {
        if (unitOnly && tc.flag != ra2::test::TestFlag::Unit) return false;
        if (filters.empty()) return true;
        const std::string low = ra2::test::toLowerAscii(tc.fullName);
        for (const std::string& f : filters) {
            if (low.find(f) != std::string::npos) return true;
        }
        return false;
    };

    if (listOnly) {
        int shown = 0;
        for (const auto& tc : tests) {
            if (!matches(tc)) continue;
            std::printf("  [%-5s] %s\n", ra2::test::testFlagLabel(tc.flag), tc.fullName.c_str());
            ++shown;
        }
        std::printf("%d test(s) listed.\n", shown);
        return 0;
    }

    const ra2::test::AssetEnv env = ra2::test::AssetEnv::discover(explicitRoot);
    if (verbose) {
        std::printf("AssetEnv:\n");
        std::printf("  repo     = %s\n", env.repoRoot.empty() ? "(not found)" : env.repoRoot.string().c_str());
        std::printf("  stock    = %s [%s]\n", env.stockRoot.empty() ? "-" : env.stockRoot.string().c_str(),
                    env.hasStock() ? "ok" : "missing");
        std::printf("  decomp   = %s [%s]\n", env.decompRoot.empty() ? "-" : env.decompRoot.string().c_str(),
                    env.hasDecomp() ? "ok" : "missing");
        std::printf("  dsl      = %s [%s]\n", env.dslRoot.empty() ? "-" : env.dslRoot.string().c_str(),
                    env.hasDsl() ? "ok" : "missing");
        std::printf("  starcore = %s [%s]\n", env.starcoreRoot.empty() ? "-" : env.starcoreRoot.string().c_str(),
                    env.hasStarcore() ? "ok" : "missing");
    }

    int passed = 0;
    int failed = 0;
    int skipped = 0;
    struct FailRecord {
        std::string fullName;
        std::vector<std::string> lines;
    };
    std::vector<FailRecord> failRecords;

    const auto suiteT0 = std::chrono::steady_clock::now();
    for (const auto& tc : tests) {
        if (!matches(tc)) continue;

        ra2::test::TestContext ctx{env, verbose};
        const auto t0 = std::chrono::steady_clock::now();
        try {
            tc.fn(ctx);
        } catch (const std::exception& e) {
            ctx.addFailure(__FILE__, __LINE__, "unhandled std::exception", e.what());
        } catch (...) {
            ctx.addFailure(__FILE__, __LINE__, "unhandled unknown C++ exception");
        }
        const auto t1 = std::chrono::steady_clock::now();
        const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

        if (ctx.skipped && ctx.ok()) {
            ++skipped;
            std::printf("[SKIP] %-42s %5lld ms  (%s)\n", tc.fullName.c_str(), ms, ctx.skipReason.c_str());
        } else if (ctx.ok()) {
            ++passed;
            if (verbose && !ctx.note.empty()) {
                std::printf("[PASS] %-42s %5lld ms  (%s)\n", tc.fullName.c_str(), ms, ctx.note.c_str());
            } else {
                std::printf("[PASS] %-42s %5lld ms\n", tc.fullName.c_str(), ms);
            }
        } else {
            ++failed;
            std::printf("[FAIL] %-42s %5lld ms\n", tc.fullName.c_str(), ms);
            for (const std::string& line : ctx.failures) {
                std::printf("       %s\n", line.c_str());
            }
            failRecords.push_back({tc.fullName, ctx.failures});
            if (failFast) break;
        }
    }
    const auto suiteT1 = std::chrono::steady_clock::now();
    const long long totalMs = std::chrono::duration_cast<std::chrono::milliseconds>(suiteT1 - suiteT0).count();

    std::printf("\nSummary: %d passed, %d failed, %d skipped (total %lld ms)\n",
                passed, failed, skipped, totalMs);

    if (failed > 0) {
        std::printf("\nFailed tests:\n");
        for (const auto& rec : failRecords) {
            std::printf("  - %s\n", rec.fullName.c_str());
            for (const std::string& line : rec.lines) {
                std::printf("      %s\n", line.c_str());
            }
        }
        std::printf("FAIL\n");
        maybePause(noPause);
        return 1;
    }

    std::printf("PASS\n");
    maybePause(noPause);
    return 0;
}
