// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <optional>
#include <regex>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/parameter_collector.hpp"

namespace pj_drone::ardupilot {

std::string formatParamValue(double value);

// Users type partial regexes while filtering, so an invalid one falls back to a substring match instead of failing.
class ParamFilter {
 public:
  explicit ParamFilter(std::string text);
  bool matches(std::string_view name) const;

 private:
  std::optional<std::regex> regex_;
  std::string lower_text_;
};

std::vector<Parameter> filterParameters(const std::vector<Parameter>& params, std::string_view text);

bool writeParamFile(const std::filesystem::path& path, const std::vector<Parameter>& params);

}  // namespace pj_drone::ardupilot
