// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <pj_base/sdk/data_source_patterns.hpp>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/sample_sink.hpp"

namespace ardupilot_detail {

/// Writes the parser's groups to the host datastore: one topic per group, one pre-registered field per column,
/// rows appended by handle, and the parser's descriptions as topic and field metadata.
class HostSink : public pj_drone::ardupilot::SampleSink {
 public:
  explicit HostSink(const PJ::sdk::SourceWriteHostView& host) : host_(host) {}

  size_t declareGroup(const std::string& name, const std::vector<pj_drone::ardupilot::FieldSpec>& fields) override;
  bool append(
      size_t group_id, int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, size_t count) override;

  /// Descriptions are a convenience on top of imported data: a host without metadata support gets none, and after
  /// the first refusal no more are sent.
  void describeGroup(size_t group_id, const pj_drone::ardupilot::GroupDescription& description) override;

  /// Why the host refused data; the import stops on it.
  const std::string& error() const {
    return error_;
  }

  /// Why the host refused a description; empty when it took them all.
  const std::string& describeError() const {
    return describe_error_;
  }

 private:
  struct Group {
    PJ::sdk::TopicHandle topic{};
    std::vector<PJ::sdk::FieldHandle> handles;  // only the columns the host accepted
    std::vector<size_t> columns;                // handles[i] is fed from values[columns[i]]
    size_t field_count = 0;                     // columns the parser declared
  };

  void fail(std::string message);

  const PJ::sdk::SourceWriteHostView& host_;
  std::vector<Group> groups_;
  std::vector<PJ::sdk::BoundFieldValue> row_;
  std::string error_;
  std::string describe_error_;
};

}  // namespace ardupilot_detail
