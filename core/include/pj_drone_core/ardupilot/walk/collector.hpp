// SPDX-License-Identifier: MIT

#pragma once

#include "pj_drone_core/ardupilot/walk/layout.hpp"
#include "pj_drone_core/ardupilot/walk/row_view.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

namespace pj_drone::ardupilot {

enum class Action {
  kContinue,
  kUnsubscribe,  // only this message id
  kStop,
  kFail,
};

class Collector {
 public:
  virtual ~Collector() = default;

  virtual bool wants(const MessageLayout& layout) = 0;

  virtual Action onRow(const RowView& row) = 0;

  virtual void finish(const WalkResult& /*result*/) {}
};

}  // namespace pj_drone::ardupilot
