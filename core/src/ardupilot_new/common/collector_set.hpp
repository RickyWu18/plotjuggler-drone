// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <array>
#include <vector>

#include "pj_drone_core/ardupilot_new/collector.hpp"

namespace pj_drone::ardupilot_new::detail {

/// The collectors of one walk, indexed by the message ids they subscribed to. A message nobody subscribed to costs one
/// empty-list test per row.
class CollectorSet {
 public:
  explicit CollectorSet(std::vector<Collector*> collectors) : collectors_(std::move(collectors)) {
    for (Collector* collector : collectors_) {
      names_.push_back(collector->names());
    }
  }

  /// Subscribes every collector that names this message and lets it resolve its fields.
  void bind(const MessageSchema& schema) {
    for (size_t i = 0; i < collectors_.size(); i++) {
      const auto& names = names_[i];
      if (std::find(names.begin(), names.end(), schema.name) == names.end()) {
        continue;
      }
      collectors_[i]->bind(schema);
      subscribers_[schema.id].push_back(collectors_[i]);
    }
  }

  bool subscribed(uint8_t id) const {
    return !subscribers_[id].empty();
  }

  /// Hands the row to its subscribers. Returns false when one asked to stop the walk.
  bool dispatch(const RowView& row) {
    std::vector<Collector*>& list = subscribers_[row.schema().id];
    for (size_t i = 0; i < list.size();) {
      const Action action = list[i]->onRow(row);
      if (action == Action::kStopAll) {
        return false;
      }
      if (action == Action::kUnsubscribe) {
        list.erase(list.begin() + static_cast<std::ptrdiff_t>(i));
      } else {
        i++;
      }
    }
    return true;
  }

  void finish(const LogInfo& info, ByteSpan log) {
    for (Collector* collector : collectors_) {
      collector->finish(info, log);
    }
  }

 private:
  std::vector<Collector*> collectors_;
  std::vector<std::vector<std::string>> names_;  // parallel to collectors_
  std::array<std::vector<Collector*>, 256> subscribers_;
};

}  // namespace pj_drone::ardupilot_new::detail
