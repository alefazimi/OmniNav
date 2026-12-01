#include "core/log.h"

#include <cstdlib>
#include <cstring>
#include <mutex>

#include <spdlog/sinks/stdout_color_sinks.h>

namespace omninav {

spdlog::level::level_enum parseLogLevel(const char* env,
                                        spdlog::level::level_enum fallback) {
  if (env == nullptr || env[0] == '\0') return fallback;
  const spdlog::level::level_enum lvl = spdlog::level::from_str(env);
  if (lvl == spdlog::level::off && std::strcmp(env, "off") != 0) return fallback;
  return lvl;
}

void initLogging() {
  // Route logs to STDERR (never pollute stdout). stderr_color_mt registers a
  // logger named "omninav" in spdlog's global registry; a second
  // registration of the same name throws spdlog_ex, so guard creation behind
  // call_once to keep initLogging() genuinely idempotent. set_pattern/
  // set_level are naturally idempotent and stay outside the guard.
  static std::once_flag once;
  std::call_once(once, [] {
    spdlog::set_default_logger(spdlog::stderr_color_mt("omninav"));
  });
  // e.g. [YYYY-MM-DD HH:MM:SS.mmm] [warn] [safety_runtime.cpp:142] msg
  spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [%s:%#] %v");
  spdlog::set_level(
      parseLogLevel(std::getenv("SWNAV_LOG_LEVEL"), spdlog::level::info));
}

}  // namespace omninav
