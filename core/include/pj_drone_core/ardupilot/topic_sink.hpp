// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/walk/format.hpp"
#include "pj_drone_core/ardupilot/walk/value_codec.hpp"

namespace pj_drone::ardupilot {

struct TopicField {
  std::string name;
  ValueType type = ValueType::kFloat64;  // kFloat64 whenever a unit multiplier other than 1 applies
  std::string unit;
  std::string description;
};

struct TopicDecl {
  std::string name;
  std::string description;
  std::vector<TopicField> fields;  // MODE also gets a derived "ModeName" field
  int instance = -1;
};

// A topic is declared lazily at its first row, so messages without rows never appear.
class TopicSink {
 public:
  virtual ~TopicSink() = default;

  virtual size_t declareTopic(const TopicDecl& topic) = 0;

  // String values point into the log and are only valid during this call.
  virtual bool append(size_t topic, int64_t timestamp_ns, const SampleValue* values, size_t count) = 0;

  // Called once after the last row, even on cancel or failure, so a buffering sink can deliver what it holds.
  // Returning false fails the decode.
  virtual bool finish() {
    return true;
  }
};

}  // namespace pj_drone::ardupilot
