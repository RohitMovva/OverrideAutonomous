#ifndef BUILD_STAMP_HPP
#define BUILD_STAMP_HPP

#include "utilities/logger.hpp"

// The link-time build stamp PROS adds to every program. common.mk (_pros_ld_timestamp)
// compiles one C line into bin/_pros_ld_timestamp.o just before each link and links it
// into the hot image (the monolith too); the cold package strips its own copy. The
// kernel's hot.c reads the same symbols, and libpros has no header declaring them, so
// they are declared here with C linkage, exactly as that C line defines them.
extern "C"
{
    /// __DATE__ " " __TIME__ of the link step, e.g. "Nov 11 2026 14:03:22" (local time)
    extern char const *const _PROS_COMPILE_TIMESTAMP;
    /// The same moment as unix seconds shifted by the build machine's UTC offset, i.e.
    /// local wall-clock time read as UTC. One token, so it is what a log search matches.
    extern const int _PROS_COMPILE_TIMESTAMP_INT;
}

/**
 * @brief Log which firmware build is running: one "BUILD" line.
 *
 * The stamp changes on every link (each upload from Windows), so two logs with the same
 * epoch ran the same binary. Logged early in initialize() and again at the start of
 * every trajectory run, beside its "Build config:" line, so each run carries it.
 * Format (tests/log_analysis/parser.py reads it; keep the two in step):
 *   BUILD epoch=<_PROS_COMPILE_TIMESTAMP_INT> stamp=<_PROS_COMPILE_TIMESTAMP>
 * The stamp contains spaces and is last on the line.
 */
inline void logBuildStamp()
{
    Logger::getInstance()->log("BUILD epoch=%d stamp=%s", _PROS_COMPILE_TIMESTAMP_INT,
                               _PROS_COMPILE_TIMESTAMP);
}

#endif // BUILD_STAMP_HPP
