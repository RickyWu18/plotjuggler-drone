// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "pj_drone_core/ardupilot_new/walk/layout.hpp"
#include "pj_drone_core/ardupilot_new/walk/le.hpp"
#include "pj_drone_core/ardupilot_new/walk/value_codec.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace pj_drone::ardupilot_new {

/// One row of a message, as a collector sees it. Only valid inside Collector::onRow(): copy what has to be kept.
///
/// Values are the log's own: no unit multiplier is applied (the multipliers are only known once the whole log is read,
/// see PrescanResult). Read a field through a FieldBinding; the index-based readers are for collectors that take every
/// field of a row.
class RowView {
 public:
  RowView(const MessageLayout& layout, const uint8_t* payload, size_t log_position, std::optional<int64_t> time_ns)
      : layout_(&layout), payload_(payload), log_position_(log_position), time_ns_(time_ns) {}

  const MessageLayout& layout() const {
    return *layout_;
  }
  /// This row's own TimeUS in nanoseconds on the boot clock; nullopt for a message without a TimeUS column.
  std::optional<int64_t> timeNs() const {
    return time_ns_;
  }
  /// Position of the first payload byte inside the log.
  size_t logPosition() const {
    return log_position_;
  }
  ByteSpan payload() const {
    return {payload_, layout_->payload_size};
  }

  /// A number field as a double; 0 for a string field.
  double number(int field) const {
    const FieldLayout& f = fieldAt(field);
    return readNumber(payload_ + f.offset, *f.format);
  }
  /// A string field without its zero padding.
  std::string_view text(int field) const {
    const FieldLayout& f = fieldAt(field);
    return detail::readText(payload_ + f.offset, f.size);
  }
  /// A field in its native type; a string field as text.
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

}  // namespace pj_drone::ardupilot_new
