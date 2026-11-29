// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/log_metadata.hpp"
#include "pj_drone_core/ardupilot/sample_sink.hpp"

namespace pj_drone::ardupilot {

/// The declared groups, held until the whole log has been read: which metadata describes the log depends on its
/// vehicle, and the VER / MSG that identify it can come after the first group.
class DeferredDescriptions {
 public:
  /// Hold one declared group: the message it belongs to and the fields as SampleSink::declareGroup received them.
  void add(size_t group, std::string message, std::vector<FieldSpec> fields);

  /// Hand every held group whose message `metadata` knows to SampleSink::describeGroup, then forget them all. A field
  /// is looked up by the name the log gives it; the log's unit wins over the metadata's, as the values are in it.
  void flush(SampleSink& sink, const LogMetadata& metadata);

 private:
  struct Group {
    size_t group = 0;
    std::string message;
    std::vector<FieldSpec> fields;
  };
  std::vector<Group> groups_;
};

}  // namespace pj_drone::ardupilot
