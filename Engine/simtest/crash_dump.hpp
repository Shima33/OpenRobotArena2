#pragma once
#include <filesystem>
#include <string>

// Installs Windows unhandled exception, std::terminate, and abort handlers
// that write a human-readable crash report (.txt) next to the executable (or in %TEMP%).
void installCrashHandler();

// Controls whether fatal error reports display a Win32 MessageBox (false for interactive launches).
void setCrashHeadless(bool headless);

// Optional context strings recorded in the crash report (safe to call from main thread).
void setCrashStage(const char* stage);
void setCrashFile(const char* filePath);
void setCrashArena(const char* arenaPath);
void setCrashBot(int slot, const char* botPath);

// Records recent raylib WARNING/ERROR/FATAL lines for inclusion in crash/startup error dialogs.
void recordGraphicsLogLine(int logLevel, const char* msg);
std::string getRecentGraphicsLogSummary();

// Displays a native OS fatal error dialog (when not headless) and logs to stderr.
void showFatalMessageBox(const char* title, const char* body);

// Writes a startup/graphics fatal report (with recent graphics logs) and shows a dialog when not headless.
void reportStartupFatal(const char* title, const char* detail);

// Returns the directory containing the current executable using wide Win32 APIs (safe for Unicode usernames).
std::filesystem::path getExecutableDirectory();

// Writes a crash report for a caught top-level C++ exception (e.g. in main()).
void reportCaughtException(const char* typeName, const char* what);

// Attaches to a parent console (for CLI invocations) or allocates a new one when forceAlloc is true.
// Preserves already-redirected pipe/file stdout/stderr handles.
void attachOrAllocConsole(bool forceAlloc);
