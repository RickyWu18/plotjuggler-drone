// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot_new/common/schema.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"

namespace pj_drone::ardupilot_new {

/// A decoded sample in its native type. A field with a unit multiplier other than 1 is delivered as double. A string
/// field ('n' 'N' 'Z') is a view into the log: valid during TopicSink::append() only.
using SampleValue = std::variant<
    int8_t, uint8_t, int16_t, uint16_t, int32_t, uint32_t, int64_t, uint64_t, float, double, std::string_view>;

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
  const MessageSchema* schema = nullptr;  // the message this topic comes from; valid for the whole decode
  int instance = -1;                      // the instance value; -1 for a message without instances
};

/// Receives decoded data. Every topic is declared before the first sample, so a host can describe and create them up
/// front (the schema carries the message's name and fields, and the LogInfo the vehicle).
class TopicSink {
 public:
  virtual ~TopicSink() = default;

  /// Returns the handle `append()` is called with.
  virtual size_t declareTopic(const TopicDecl& topic) = 0;

  /// `values` holds one entry per declared field. Return false to abort the decode.
  virtual bool append(size_t topic, int64_t timestamp_ns, const SampleValue* values, size_t count) = 0;
};

}  // namespace pj_drone::ardupilot_new
