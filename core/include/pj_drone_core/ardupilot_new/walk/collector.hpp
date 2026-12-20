// SPDX-License-Identifier: MIT

#pragma once

#include "pj_drone_core/ardupilot_new/walk/layout.hpp"
#include "pj_drone_core/ardupilot_new/walk/row_view.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace pj_drone::ardupilot_new {

/// What a collector wants after a row.
enum class Action {
  kContinue,
  kUnsubscribe,  // no more rows of this message id (the collector's other messages are not affected)
  kStop,         // end the walk: Status::kStopped
  kFail,         // end the walk: Status::kFailed
};

/// Takes part in a walk (see walk()): every job is a walk with a list of collectors. A collector is called on the
/// walking thread only.
///
///   class MaxAlt : public Collector {
///     FieldBinding<double> alt_{"BARO.Alt"};
///     bool wants(const MessageLayout& l) override { return alt_.bind(l); }
///     Action onRow(const RowView& row) override { max_ = std::max(max_, alt_.read(row)); return Action::kContinue; }
///     double max_ = 0;
///   };
class Collector {
 public:
  virtual ~Collector() = default;

  /// A layout has come into force for its id. Return true to receive the rows of that id. The layout stays valid for
  /// the whole walk.
  virtual bool wants(const MessageLayout& layout) = 0;

  virtual Action onRow(const RowView& row) = 0;

  /// The walk is over (also after a cancel, a stop or a failure).
  virtual void finish(const WalkResult& /*result*/) {}
};

}  // namespace pj_drone::ardupilot_new
