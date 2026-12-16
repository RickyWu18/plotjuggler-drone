// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/common/le.hpp"
#include "pj_drone_core/ardupilot_new/common/log_info.hpp"
#include "pj_drone_core/ardupilot_new/common/schema.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"
#include "pj_drone_core/ardupilot_new/common/value_codec.hpp"

namespace pj_drone::ardupilot_new {

/// One row of a message, as a collector sees it. Only valid inside Collector::onRow(): copy what has to be kept.
///
/// Values are the log's own: no unit multiplier is applied. The multiplier of a field can still change while the walk
/// is going (UNIT / MULT / FMTU rows may come late), so a collector that wants physical values scales them in finish(),
/// with the final FieldSchema::scale.
class RowView {
 public:
  RowView(const MessageSchema& schema, const uint8_t* payload, size_t log_position, int64_t timestamp_ns)
      : schema_(&schema), payload_(payload), log_position_(log_position), timestamp_ns_(timestamp_ns) {}

  const MessageSchema& schema() const {
    return *schema_;
  }
  /// The row's TimeUS in nanoseconds on the boot clock; a message without one takes the time of the last row that had
  /// one.
  int64_t rawTimestampNs() const {
    return timestamp_ns_;
  }
  /// Position of the first payload byte inside the log.
  size_t logPosition() const {
    return log_position_;
  }

  /// The field's bytes read as `T`; the caller picks a `T` that matches the field's format character.
  template <typename T>
  T raw(int field) const {
    return detail::readLe<T>(bytes(field));
  }
  /// A number field as a double (unscaled).
  double number(int field) const {
    const FieldSchema& f = schema_->fields[static_cast<size_t>(field)];
    return decodeDouble(payload_ + f.offset, f.fmt);
  }
  /// A string field, without its zero padding.
  std::string_view str(int field) const {
    const FieldSchema& f = schema_->fields[static_cast<size_t>(field)];
    return detail::readText(payload_ + f.offset, f.size);
  }
  /// The first byte of a field.
  const uint8_t* bytes(int field) const {
    return payload_ + schema_->fields[static_cast<size_t>(field)].offset;
  }

 private:
  const MessageSchema* schema_;
  const uint8_t* payload_;
  size_t log_position_;
  int64_t timestamp_ns_;
};

/// What a collector wants after a row.
enum class Action {
  kContinue,
  kUnsubscribe,  // no more rows of this message (other messages of the collector are not affected)
  kStopAll,      // end the walk: the result has Status::kStopped
};

/// Gathers data from the rows of the messages it names, during a walk that happens anyway (extract() or decode()).
/// A collector is called on the walking thread only.
class Collector {
 public:
  virtual ~Collector() = default;

  /// The names of the messages to receive. Read once, when the walk starts.
  virtual std::vector<std::string> names() const = 0;

  /// The FMT definition of a subscribed message has been read: the place to resolve field indices once instead of per
  /// row. Called once per message id.
  virtual void bind(const MessageSchema& /*schema*/) {}

  virtual Action onRow(const RowView& row) = 0;

  /// The walk is over (also after a cancel or a stop): `info` is as complete as the walk got, `log` is the whole log.
  virtual void finish(const LogInfo& /*info*/, ByteSpan /*log*/) {}
};

}  // namespace pj_drone::ardupilot_new
