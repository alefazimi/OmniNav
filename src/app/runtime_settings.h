#pragma once

// Overlay tuning values on Params; geometry and buffer sizes stay compiled.
// Unknown keys, invalid types and out-of-range values are errors. Durations use seconds in YAML.

#include "core/params.h"

#include <string>

namespace omninav {

// Load `path`, overlay onto default-constructed Params, validate, return.
// Throws std::runtime_error on any config error (see contract above).
Params loadRuntimeSettings(const std::string& path);

} // namespace omninav
