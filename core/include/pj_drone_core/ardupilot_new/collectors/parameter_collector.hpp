// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

namespace pj_drone::ardupilot_new {

struct Parameter {
  std::string name;
  double value = 0.0;
};

/// PARM: the last value of every parameter, in the order the log first names them.
class ParameterCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return bindAll(layout, name_, value_);
  }
  Action onRow(const RowView& row) override;

  /// The parameters, once the walk has ended. Empties this collector.
  std::vector<Parameter> take();

 private:
  FieldBinding<std::string_view> name_{"PARM.Name"};
  FieldBinding<std::optional<float>> value_{"PARM.Value"};
  std::vector<Parameter> parameters_;
  std::unordered_map<std::string, size_t> index_;
};

}  // namespace pj_drone::ardupilot_new
