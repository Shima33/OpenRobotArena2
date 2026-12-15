#pragma once

// Installs Windows unhandled exception, std::terminate, and abort handlers
// that write a human-readable crash report (.txt) next to the executable.
void installCrashHandler();

// Optional context strings recorded in the crash report (safe to call from main thread).
void setCrashStage(const char* stage);
void setCrashFile(const char* filePath);
void setCrashArena(const char* arenaPath);
void setCrashBot(int slot, const char* botPath);

// Writes a crash report for a caught top-level C++ exception (e.g. in main()).
void reportCaughtException(const char* typeName, const char* what);
