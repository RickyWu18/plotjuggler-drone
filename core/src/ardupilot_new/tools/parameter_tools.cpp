// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/tools/parameter_tools.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <utility>

namespace pj_drone::ardupilot_new {

namespace {

std::string toLower(std::string_view s) {
  std::string out(s);
  std::transform(
      out.begin(), out.end(), out.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return out;
}

}  // namespace

std::string formatParamValue(double value) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.8g", value);
  return buf;
}

ParamFilter::ParamFilter(std::string text) : lower_text_(toLower(text)) {
  try {
    regex_.emplace(text, std::regex::ECMAScript | std::regex::icase);
  } catch (const std::regex_error&) {
    // Not a valid expression: matches() falls back to a substring search.
  }
}

bool ParamFilter::matches(std::string_view name) const {
  if (lower_text_.empty()) {
    return true;
  }
  if (regex_) {
    return std::regex_search(name.begin(), name.end(), *regex_);
  }
  return toLower(name).find(lower_text_) != std::string::npos;
}

std::vector<Parameter> filterParameters(const std::vector<Parameter>& params, std::string_view text) {
  const ParamFilter filter{std::string(text)};
  std::vector<Parameter> out;
  for (const auto& p : params) {
    if (filter.matches(p.name)) {
      out.push_back(p);
    }
  }
  std::sort(out.begin(), out.end(), [](const Parameter& a, const Parameter& b) { return a.name < b.name; });
  return out;
}

bool writeParamFile(const std::filesystem::path& path, const std::vector<Parameter>& params) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    return false;
  }
  for (const auto& p : params) {
    out << p.name << ',' << formatParamValue(p.value) << '\n';
  }
  return out.good();
}

}  // namespace pj_drone::ardupilot_new
