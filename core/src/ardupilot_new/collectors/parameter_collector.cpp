// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/parameter_collector.hpp"

#include <utility>

namespace pj_drone::ardupilot_new {

Action ParameterCollector::onRow(const RowView& row) {
  const std::string_view name = name_.read(row);
  if (name.empty()) {
    return Action::kContinue;
  }
  const double value = value_.read(row).value_or(0.0f);
  const auto known = index_.find(std::string(name));
  if (known != index_.end()) {
    parameters_[known->second].value = value;
  } else {
    index_.emplace(std::string(name), parameters_.size());
    parameters_.push_back({std::string(name), value});
  }
  return Action::kContinue;
}

std::vector<Parameter> ParameterCollector::take() {
  index_.clear();
  return std::exchange(parameters_, {});
}

}  // namespace pj_drone::ardupilot_new
