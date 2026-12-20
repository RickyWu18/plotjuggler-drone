// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "pj_drone_core/ardupilot/walk/layout.hpp"
#include "pj_drone_core/ardupilot/walk/le.hpp"
#include "pj_drone_core/ardupilot/walk/value_codec.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

namespace pj_drone::ardupilot {

// Only valid inside Collector::onRow(). Values are raw: unit multipliers are only known after the whole log is read
// (see PrescanResult).
class RowView {
 public:
  RowView(const MessageLayout& layout, const uint8_t* payload, size_t log_position, std::optional<int64_t> time_ns)
      : layout_(&layout), payload_(payload), log_position_(log_position), time_ns_(time_ns) {}

  const MessageLayout& layout() const {
    return *layout_;
  }
  std::optional<int64_t> timeNs() const {
    return time_ns_;
  }
  size_t logPosition() const {
    return log_position_;
  }
  ByteSpan payload() const {
    return {payload_, layout_->payload_size};
  }

  double number(int field) const {
    const FieldLayout& f = fieldAt(field);
    return readNumber(payload_ + f.offset, *f.format);
  }
  std::string_view text(int field) const {
    const FieldLayout& f = fieldAt(field);
    return detail::readText(payload_ + f.offset, f.size);
  }
  SampleValue value(int field) const {
    const FieldLayout& f = fieldAt(field);
    if (f.format->kind == FieldKind::kString) {
      return detail::readText(payload_ + f.offset, f.size);
    }
    return readNative(payload_ + f.offset, *f.format);
  }

 private:
  const FieldLayout& fieldAt(int field) const {
    return layout_->fields[static_cast<size_t>(field)];
  }

  const MessageLayout* layout_;
  const uint8_t* payload_;
  size_t log_position_;
  std::optional<int64_t> time_ns_;
};

}  // namespace pj_drone::ardupilot
