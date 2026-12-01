#pragma once

// Cold-path logging only. Synchronous text I/O must not block control ticks or frame processing.

#include <spdlog/spdlog.h>

namespace omninav {

// Resolve a level from an env string. Returns `fallback` when env is null/empty
// OR unrecognized; only the literal "off" disables. (spdlog::level::from_str
// maps any unknown token to off, which we must NOT treat as a deliberate off.)
spdlog::level::level_enum parseLogLevel(const char* env,
                                        spdlog::level::level_enum fallback);

// Configure the default logger once at startup: the [time|LEVEL|file:line|msg]
// pattern and the minimum level from SWNAV_LOG_LEVEL (default info). Idempotent.
void initLogging();

}  // namespace omninav

// file:line capture REQUIRES the SPDLOG_* macros — they bake __FILE__/__LINE__
// into a source_loc that the %s:%# pattern fields print. Plain spdlog::info()
// leaves those fields empty, so the wrapper is macro-based by necessity.
#define SWNAV_LOG_TRACE(...) SPDLOG_TRACE(__VA_ARGS__)
#define SWNAV_LOG_DEBUG(...) SPDLOG_DEBUG(__VA_ARGS__)
#define SWNAV_LOG_INFO(...)  SPDLOG_INFO(__VA_ARGS__)
#define SWNAV_LOG_WARN(...)  SPDLOG_WARN(__VA_ARGS__)
#define SWNAV_LOG_ERROR(...) SPDLOG_ERROR(__VA_ARGS__)
#define SWNAV_LOG_FATAL(...) SPDLOG_CRITICAL(__VA_ARGS__)
