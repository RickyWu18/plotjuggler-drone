// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

struct Parameter {
  std::string name;
  double value = 0.0;
};

// Keeps the last value of each parameter, in first-seen order.
class ParameterCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return bindAll(layout, name_, value_);
  }
  Action onRow(const RowView& row) override;

  std::vector<Parameter> take();

 private:
  FieldBinding<std::string_view> name_{"PARM.Name"};
  FieldBinding<std::optional<float>> value_{"PARM.Value"};
  std::vector<Parameter> parameters_;
  std::unordered_map<std::string, size_t> index_;
};

}  // namespace pj_drone::ardupilot
