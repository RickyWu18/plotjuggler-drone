// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <optional>
#include <regex>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/collectors/parameter_collector.hpp"

namespace pj_drone::ardupilot_new {

/// "%.8g" — the text shown for, and exported with, a parameter value.
std::string formatParamValue(double value);

/// Case-insensitive parameter-name filter. The text is a regular expression (searched, not anchored); when it is
/// not a valid expression it falls back to a case-insensitive substring match. Empty text matches everything.
class ParamFilter {
 public:
  explicit ParamFilter(std::string text);
  bool matches(std::string_view name) const;

 private:
  std::optional<std::regex> regex_;  // empty when the text is not a valid expression
  std::string lower_text_;           // substring fallback; empty text matches everything
};

/// The parameters whose name matches the filter `text` (see ParamFilter), ordered by name (ascending).
std::vector<Parameter> filterParameters(const std::vector<Parameter>& params, std::string_view text);

/// Writes one "name,value\n" line per parameter (in the given order) to `path`, replacing the file.
/// False when the file cannot be written.
bool writeParamFile(const std::filesystem::path& path, const std::vector<Parameter>& params);

}  // namespace pj_drone::ardupilot_new
