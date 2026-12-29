#include "crash_dump.hpp"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <csignal>
#include <exception>
#include <mutex>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <dbghelp.h>
#endif

namespace {

constexpr int kMaxSlots = 64;
constexpr int kMaxGfxLogs = 8;
constexpr size_t kGfxLogCap = 256;

char g_stage[128] = "startup";
char g_file[512] = "";
char g_arena[512] = "";
char g_bots[kMaxSlots][512] = {};
std::atomic<bool> g_crashHeadless{false};

std::mutex g_gfxLogMtx;
char g_gfxLogs[kMaxGfxLogs][kGfxLogCap] = {};
int g_gfxLogHead = 0;
int g_gfxLogCount = 0;

void copyStr(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    std::snprintf(dst, cap, "%s", src);
}

const char* gfxLevelName(int lvl) {
    // Matches raylib TraceLogLevel: LOG_WARNING=4, LOG_ERROR=5, LOG_FATAL=6
    switch (lvl) {
        case 4: return "WARNING";
        case 5: return "ERROR";
        case 6: return "FATAL";
        default: return "LOG";
    }
}

#ifdef _WIN32

volatile LONG g_handlingCrash = 0;

const char* exceptionName(DWORD code) {
    switch (code) {
        case EXCEPTION_ACCESS_VIOLATION:         return "EXCEPTION_ACCESS_VIOLATION";
        case EXCEPTION_ARRAY_BOUNDS_EXCEEDED:    return "EXCEPTION_ARRAY_BOUNDS_EXCEEDED";
        case EXCEPTION_BREAKPOINT:               return "EXCEPTION_BREAKPOINT";
        case EXCEPTION_DATATYPE_MISALIGNMENT:    return "EXCEPTION_DATATYPE_MISALIGNMENT";
        case EXCEPTION_FLT_DENORMAL_OPERAND:     return "EXCEPTION_FLT_DENORMAL_OPERAND";
        case EXCEPTION_FLT_DIVIDE_BY_ZERO:       return "EXCEPTION_FLT_DIVIDE_BY_ZERO";
        case EXCEPTION_FLT_INVALID_OPERATION:    return "EXCEPTION_FLT_INVALID_OPERATION";
        case EXCEPTION_FLT_OVERFLOW:             return "EXCEPTION_FLT_OVERFLOW";
        case EXCEPTION_ILLEGAL_INSTRUCTION:      return "EXCEPTION_ILLEGAL_INSTRUCTION";
        case EXCEPTION_IN_PAGE_ERROR:            return "EXCEPTION_IN_PAGE_ERROR";
        case EXCEPTION_INT_DIVIDE_BY_ZERO:       return "EXCEPTION_INT_DIVIDE_BY_ZERO";
        case EXCEPTION_INT_OVERFLOW:             return "EXCEPTION_INT_OVERFLOW";
        case EXCEPTION_INVALID_DISPOSITION:      return "EXCEPTION_INVALID_DISPOSITION";
        case EXCEPTION_NONCONTINUABLE_EXCEPTION: return "EXCEPTION_NONCONTINUABLE_EXCEPTION";
        case EXCEPTION_PRIV_INSTRUCTION:         return "EXCEPTION_PRIV_INSTRUCTION";
        case EXCEPTION_STACK_OVERFLOW:           return "EXCEPTION_STACK_OVERFLOW";
        default:                                 return "UNKNOWN_EXCEPTION";
    }
}

FILE* openCrashFile(const SYSTEMTIME& st, std::filesystem::path& outPath) {
    wchar_t fileName[128] = {};
    std::swprintf(fileName, 128, L"OpenRobotArena2_crash_%04u%02u%02u_%02u%02u%02u.txt",
                  st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);

    // 1. Try next to the executable (wide path for Unicode usernames).
    try {
        std::filesystem::path exeDir = getExecutableDirectory();
        if (!exeDir.empty()) {
            std::filesystem::path p = exeDir / fileName;
            FILE* f = _wfopen(p.c_str(), L"w");
            if (f) { outPath = p; return f; }
        }
    } catch (...) {
    }

    // 2. Fall back to %TEMP% (handles Program Files and Defender Controlled Folder Access in My Documents).
    wchar_t tempDir[MAX_PATH] = {};
    DWORD tempLen = GetTempPathW(MAX_PATH, tempDir);
    if (tempLen > 0 && tempLen < MAX_PATH) {
        try {
            std::filesystem::path p = std::filesystem::path(tempDir) / fileName;
            FILE* f = _wfopen(p.c_str(), L"w");
            if (f) { outPath = p; return f; }
        } catch (...) {
        }
    }

    // 3. Final fallback: current working directory.
    FILE* f = _wfopen(fileName, L"w");
    if (f) outPath = std::filesystem::path(fileName);
    return f;
}

std::string pathToUtf8(const std::filesystem::path& p) {
    try {
        const auto u8 = p.u8string();
        return std::string(reinterpret_cast<const char*>(u8.data()), u8.size());
    } catch (...) {
        return {};
    }
}

void writeStackTrace(FILE* f, HANDLE proc, HANDLE thread, CONTEXT* ctxIn) {
    CONTEXT ctx = *ctxIn;
    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS);
    SymInitialize(proc, nullptr, TRUE);

    STACKFRAME64 frame = {};
#ifdef _M_X64
    DWORD machine = IMAGE_FILE_MACHINE_AMD64;
    frame.AddrPC.Offset = ctx.Rip;
    frame.AddrFrame.Offset = ctx.Rbp;
    frame.AddrStack.Offset = ctx.Rsp;
#elif defined(_M_IX86)
    DWORD machine = IMAGE_FILE_MACHINE_I386;
    frame.AddrPC.Offset = ctx.Eip;
    frame.AddrFrame.Offset = ctx.Ebp;
    frame.AddrStack.Offset = ctx.Esp;
#else
    DWORD machine = IMAGE_FILE_MACHINE_ARM64;
    frame.AddrPC.Offset = ctx.Pc;
    frame.AddrFrame.Offset = ctx.Fp;
    frame.AddrStack.Offset = ctx.Sp;
#endif
    frame.AddrPC.Mode = AddrModeFlat;
    frame.AddrFrame.Mode = AddrModeFlat;
    frame.AddrStack.Mode = AddrModeFlat;

    std::fprintf(f, "\nStack Trace:\n");
    alignas(SYMBOL_INFO) char symBuf[sizeof(SYMBOL_INFO) + 512] = {};
    SYMBOL_INFO* sym = reinterpret_cast<SYMBOL_INFO*>(symBuf);
    sym->SizeOfStruct = sizeof(SYMBOL_INFO);
    sym->MaxNameLen = 511;

    for (int i = 0; i < 64; ++i) {
        if (!StackWalk64(machine, proc, thread, &frame, &ctx, nullptr,
                         SymFunctionTableAccess64, SymGetModuleBase64, nullptr)) {
            break;
        }
        if (frame.AddrPC.Offset == 0) break;

        DWORD64 addr = frame.AddrPC.Offset;
        DWORD64 modBase = SymGetModuleBase64(proc, addr);
        char modPath[MAX_PATH] = "<unknown>";
        if (modBase) {
            GetModuleFileNameA(reinterpret_cast<HMODULE>(modBase), modPath, MAX_PATH);
        }
        const char* modName = std::strrchr(modPath, '\\');
        modName = modName ? (modName + 1) : modPath;

        DWORD64 disp = 0;
        bool hasSym = SymFromAddr(proc, addr, &disp, sym) != FALSE;

        IMAGEHLP_LINE64 line = {};
        line.SizeOfStruct = sizeof(IMAGEHLP_LINE64);
        DWORD lineDisp = 0;
        bool hasLine = SymGetLineFromAddr64(proc, addr, &lineDisp, &line) != FALSE;

        if (hasSym && hasLine) {
            std::fprintf(f, "  #%02d  0x%016llX  %s!%s + 0x%llX (%s:%lu)\n",
                         i, static_cast<unsigned long long>(addr), modName, sym->Name,
                         static_cast<unsigned long long>(disp), line.FileName, line.LineNumber);
        } else if (hasSym) {
            std::fprintf(f, "  #%02d  0x%016llX  %s!%s + 0x%llX\n",
                         i, static_cast<unsigned long long>(addr), modName, sym->Name,
                         static_cast<unsigned long long>(disp));
        } else {
            DWORD64 off = modBase ? (addr - modBase) : addr;
            std::fprintf(f, "  #%02d  0x%016llX  %s + 0x%llX\n",
                         i, static_cast<unsigned long long>(addr), modName,
                         static_cast<unsigned long long>(off));
        }
    }
    SymCleanup(proc);
}

std::string writeCrashReport(const char* reason, EXCEPTION_POINTERS* ep, bool showDialog) {
    if (InterlockedExchange(&g_handlingCrash, 1) != 0) return {};

    SYSTEMTIME st{};
    GetLocalTime(&st);

    std::filesystem::path writtenPath;
    FILE* f = openCrashFile(st, writtenPath);
    const std::string gfxSummary = getRecentGraphicsLogSummary();
    const std::string writtenUtf8 = writtenPath.empty() ? std::string{} : pathToUtf8(writtenPath);

    if (f) {
        std::fprintf(f, "OpenRobotArena2 Crash Report\n");
        std::fprintf(f, "============================\n");
        std::fprintf(f, "Time:    %04u-%02u-%02u %02u:%02u:%02u\n",
                     st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
        std::fprintf(f, "Reason:  %s\n", reason ? reason : "Unhandled exception");
        std::fprintf(f, "CmdLine: %s\n", GetCommandLineA());
        std::fprintf(f, "\nActive Context:\n");
        std::fprintf(f, "  Stage: %s\n", g_stage[0] ? g_stage : "<none>");
        std::fprintf(f, "  File:  %s\n", g_file[0] ? g_file : "<none>");
        std::fprintf(f, "  Arena: %s\n", g_arena[0] ? g_arena : "<none>");
        for (int i = 0; i < kMaxSlots; ++i) {
            if (g_bots[i][0]) std::fprintf(f, "  Slot %d: %s\n", i + 1, g_bots[i]);
        }

        if (!gfxSummary.empty()) {
            std::fprintf(f, "\nRecent Graphics/Raylib Logs:\n%s\n", gfxSummary.c_str());
        }

        if (ep && ep->ExceptionRecord) {
            EXCEPTION_RECORD* er = ep->ExceptionRecord;
            std::fprintf(f, "\nException:\n");
            std::fprintf(f, "  Code:    0x%08lX (%s)\n", er->ExceptionCode, exceptionName(er->ExceptionCode));
            std::fprintf(f, "  Address: 0x%p\n", er->ExceptionAddress);
            if ((er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION || er->ExceptionCode == EXCEPTION_IN_PAGE_ERROR)
                && er->NumberParameters >= 2) {
                const char* op = er->ExceptionInformation[0] == 0 ? "reading"
                               : er->ExceptionInformation[0] == 1 ? "writing"
                               : er->ExceptionInformation[0] == 8 ? "executing" : "accessing";
                std::fprintf(f, "  Detail:  %s address 0x%016llX\n",
                             op, static_cast<unsigned long long>(er->ExceptionInformation[1]));
            }
        }

        CONTEXT localCtx{};
        CONTEXT* ctxPtr = (ep && ep->ContextRecord) ? ep->ContextRecord : nullptr;
        if (!ctxPtr) {
            RtlCaptureContext(&localCtx);
            ctxPtr = &localCtx;
        }

#ifdef _M_X64
        std::fprintf(f, "\nRegisters (x64):\n");
        std::fprintf(f, "  RIP=0x%016llX  RSP=0x%016llX  RBP=0x%016llX\n",
                     ctxPtr->Rip, ctxPtr->Rsp, ctxPtr->Rbp);
        std::fprintf(f, "  RAX=0x%016llX  RBX=0x%016llX  RCX=0x%016llX  RDX=0x%016llX\n",
                     ctxPtr->Rax, ctxPtr->Rbx, ctxPtr->Rcx, ctxPtr->Rdx);
        std::fprintf(f, "  RSI=0x%016llX  RDI=0x%016llX  R8 =0x%016llX  R9 =0x%016llX\n",
                     ctxPtr->Rsi, ctxPtr->Rdi, ctxPtr->R8, ctxPtr->R9);
#endif

        writeStackTrace(f, GetCurrentProcess(), GetCurrentThread(), ctxPtr);
        std::fclose(f);

        std::fprintf(stderr, "\n[CRASH] Crash report written to: %s\n", writtenUtf8.c_str());
    } else {
        std::fprintf(stderr, "\n[CRASH] %s (stage=%s; failed to open crash log file)\n",
                     reason ? reason : "Unhandled exception", g_stage[0] ? g_stage : "<none>");
    }

    if (showDialog && !g_crashHeadless.load(std::memory_order_relaxed)) {
        std::string body = std::string("OpenRobotArena2 encountered a fatal error and had to close.\n\n")
                         + "Reason: " + (reason ? reason : "Unhandled exception") + "\n"
                         + "Stage: " + (g_stage[0] ? g_stage : "<none>");
        if (!gfxSummary.empty()) {
            body += "\n\nRecent graphics logs:\n" + gfxSummary;
        }
        if (!writtenUtf8.empty()) {
            body += "\n\nCrash report written to:\n" + writtenUtf8;
        } else {
            body += "\n\n(Could not write a crash report file — folder may be read-only or blocked by Defender Controlled Folder Access.)";
        }
        MessageBoxA(nullptr, body.c_str(), "OpenRobotArena2 — Crash", MB_OK | MB_ICONERROR);
    }
    return writtenUtf8;
}

LONG WINAPI unhandledExceptionFilter(EXCEPTION_POINTERS* ep) {
    writeCrashReport("Unhandled Win32 Exception", ep, true);
    return EXCEPTION_EXECUTE_HANDLER;
}

void terminateHandler() {
    char reason[512] = "std::terminate called";
    if (auto eptr = std::current_exception()) {
        try {
            std::rethrow_exception(eptr);
        } catch (const std::exception& e) {
            std::snprintf(reason, sizeof(reason), "Unhandled C++ exception: %s", e.what());
        } catch (...) {
            std::snprintf(reason, sizeof(reason), "Unhandled non-std C++ exception");
        }
    }
    writeCrashReport(reason, nullptr, true);
    std::_Exit(1);
}

void signalHandler(int sig) {
    char reason[128];
    std::snprintf(reason, sizeof(reason), "Fatal signal %d", sig);
    writeCrashReport(reason, nullptr, true);
    std::_Exit(1);
}

#endif // _WIN32

} // namespace

void installCrashHandler() {
#ifdef _WIN32
    SetUnhandledExceptionFilter(unhandledExceptionFilter);
    std::set_terminate(terminateHandler);
    std::signal(SIGABRT, signalHandler);
#endif
}

void setCrashHeadless(bool headless) {
    g_crashHeadless.store(headless, std::memory_order_relaxed);
}

void setCrashStage(const char* stage) { copyStr(g_stage, sizeof(g_stage), stage); }
void setCrashFile(const char* filePath) { copyStr(g_file, sizeof(g_file), filePath); }
void setCrashArena(const char* arenaPath) { copyStr(g_arena, sizeof(g_arena), arenaPath); }
void setCrashBot(int slot, const char* botPath) {
    if (slot >= 0 && slot < kMaxSlots) copyStr(g_bots[slot], sizeof(g_bots[slot]), botPath);
}

void recordGraphicsLogLine(int logLevel, const char* msg) {
    if (!msg || !msg[0] || logLevel < 4) return;
    std::lock_guard<std::mutex> lk(g_gfxLogMtx);
    char* slot = g_gfxLogs[g_gfxLogHead];
    std::snprintf(slot, kGfxLogCap, "%s: %s", gfxLevelName(logLevel), msg);
    g_gfxLogHead = (g_gfxLogHead + 1) % kMaxGfxLogs;
    if (g_gfxLogCount < kMaxGfxLogs) ++g_gfxLogCount;
}

std::string getRecentGraphicsLogSummary() {
    std::lock_guard<std::mutex> lk(g_gfxLogMtx);
    std::string out;
    const int start = (g_gfxLogHead - g_gfxLogCount + kMaxGfxLogs) % kMaxGfxLogs;
    for (int i = 0; i < g_gfxLogCount; ++i) {
        if (!out.empty()) out += '\n';
        out += "  ";
        out += g_gfxLogs[(start + i) % kMaxGfxLogs];
    }
    return out;
}

void showFatalMessageBox(const char* title, const char* body) {
    std::fprintf(stderr, "\n[FATAL] %s\n%s\n", title ? title : "Fatal Error", body ? body : "");
#ifdef _WIN32
    if (!g_crashHeadless.load(std::memory_order_relaxed)) {
        MessageBoxA(nullptr, body ? body : "", title ? title : "OpenRobotArena2 — Error", MB_OK | MB_ICONERROR);
    }
#endif
}

void reportStartupFatal(const char* title, const char* detail) {
    const std::string gfxSummary = getRecentGraphicsLogSummary();
    std::string written;
#ifdef _WIN32
    written = writeCrashReport(detail ? detail : (title ? title : "Startup fatal error"), nullptr, false);
#endif
    std::string body = detail ? detail : "Fatal startup error.";
    if (!gfxSummary.empty()) {
        body += "\n\nRecent graphics logs:\n" + gfxSummary;
    }
    if (!written.empty()) {
        body += "\n\nCrash report written to:\n" + written;
    }
    showFatalMessageBox(title ? title : "OpenRobotArena2 — Startup Error", body.c_str());
}

std::filesystem::path getExecutableDirectory() {
#ifdef _WIN32
    wchar_t wideBuf[32768] = {};
    DWORD len = GetModuleFileNameW(nullptr, wideBuf, 32767);
    if (len > 0 && len < 32767) {
        return std::filesystem::path(wideBuf).parent_path();
    }
#endif
    try {
        return std::filesystem::current_path();
    } catch (...) {
        return {};
    }
}

void reportCaughtException(const char* typeName, const char* what) {
    char reason[1024];
    if (typeName && std::strcmp(typeName, "unknown") == 0) {
        std::snprintf(reason, sizeof(reason),
                      "Non-std::exception throw caught by catch(...) (%s)",
                      what ? what : "unknown thrown object");
    } else {
        std::snprintf(reason, sizeof(reason), "Uncaught C++ exception (%s): %s",
                      typeName ? typeName : "unknown", what ? what : "<no message>");
    }
#ifdef _WIN32
    writeCrashReport(reason, nullptr, true);
#else
    std::fprintf(stderr, "\n[CRASH] %s (stage=%s, file=%s)\n",
                 reason, g_stage, g_file);
#endif
}

void attachOrAllocConsole(bool forceAlloc) {
#ifdef _WIN32
    auto hasStream = [](DWORD stdId) -> bool {
        HANDLE h = GetStdHandle(stdId);
        return h != nullptr && h != INVALID_HANDLE_VALUE && GetFileType(h) != FILE_TYPE_UNKNOWN;
    };
    const bool outOk = hasStream(STD_OUTPUT_HANDLE);
    const bool errOk = hasStream(STD_ERROR_HANDLE);
    if (outOk && errOk) return;

    bool haveConsole = (AttachConsole(ATTACH_PARENT_PROCESS) != 0);
    if (!haveConsole && forceAlloc) {
        haveConsole = (AllocConsole() != 0);
    }
    if (!haveConsole) return;

    FILE* fp = nullptr;
    if (!outOk) freopen_s(&fp, "CONOUT$", "w", stdout);
    if (!errOk) freopen_s(&fp, "CONOUT$", "w", stderr);
#else
    (void)forceAlloc;
#endif
}
