// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/format.hpp"
#include "pj_drone_core/ardupilot_new/walk/value_codec.hpp"

namespace pj_drone::ardupilot_new {

// A decoded sample is a SampleValue (walk/value_codec.hpp) in its native type; a field with a unit multiplier other
// than 1 is delivered as double. A string field ('n' 'N' 'Z') is a view into the log: valid during
// TopicSink::append() only.

struct TopicField {
  std::string name;
  ValueType type = ValueType::kFloat64;
  std::string unit;         // the log's unit, else the one of the logger metadata; empty when neither gives one
  std::string description;  // from the logger metadata; empty when it has none
};

/// One topic: a message type, or one instance of a message type that has instances.
struct TopicDecl {
  std::string name;                // "ATT", or "GPS/0" ("GPS/#0" with DecodeOptions::hash_instance) for an instance
  std::string description;         // what the logger metadata says about the message; empty when it has none
  std::vector<TopicField> fields;  // the message's numeric and string fields in log order (array fields are left out);
                                   // MODE gets a derived string field "ModeName" after them
  int instance = -1;               // the instance value; -1 for a message without instances
};

/// Receives decoded data. A topic is declared when its first row comes, right before that row's append(): a message
/// (or an instance) without rows is never declared. Declarations and rows interleave.
class TopicSink {
 public:
  virtual ~TopicSink() = default;

  /// Returns the handle `append()` is called with.
  virtual size_t declareTopic(const TopicDecl& topic) = 0;

  /// `values` holds one entry per declared field. Return false to abort the decode (Status::kFailed).
  virtual bool append(size_t topic, int64_t timestamp_ns, const SampleValue* values, size_t count) = 0;
};

}  // namespace pj_drone::ardupilot_new
