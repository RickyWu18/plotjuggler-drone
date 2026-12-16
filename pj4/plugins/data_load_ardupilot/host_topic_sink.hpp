// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <pj_base/sdk/data_source_patterns.hpp>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot_new/topic_sink.hpp"

namespace ardupilot_detail {

/// Writes the topics of pj_drone::ardupilot_new::decode() to the host datastore: one topic per declared topic, one
/// pre-registered field per column, rows appended by handle. The topic's and fields' descriptions and units arrive with
/// the declaration, so they go to the host as topic and field metadata right there.
class HostTopicSink : public pj_drone::ardupilot_new::TopicSink {
 public:
  explicit HostTopicSink(const PJ::sdk::SourceWriteHostView& host) : host_(host) {}

  size_t declareTopic(const pj_drone::ardupilot_new::TopicDecl& topic) override;
  bool append(
      size_t topic_id, int64_t timestamp_ns, const pj_drone::ardupilot_new::SampleValue* values, size_t count) override;

  /// Why the host refused data; the import stops on it.
  const std::string& error() const {
    return error_;
  }

  /// Why the host refused a description; empty when it took them all. Descriptions are a convenience on top of imported
  /// data: a host without metadata support gets none, and after the first refusal no more are sent.
  const std::string& describeError() const {
    return describe_error_;
  }

 private:
  struct Topic {
    PJ::sdk::TopicHandle handle{};
    std::vector<PJ::sdk::FieldHandle> fields;  // only the columns the host accepted
    std::vector<size_t> columns;               // fields[i] is fed from values[columns[i]]
    size_t column_count = 0;                   // columns the decode declared
  };

  void describe(const Topic& topic, const pj_drone::ardupilot_new::TopicDecl& decl);
  void fail(std::string message);

  const PJ::sdk::SourceWriteHostView& host_;
  std::vector<Topic> topics_;
  std::vector<PJ::sdk::BoundFieldValue> row_;
  std::string error_;
  std::string describe_error_;
};

}  // namespace ardupilot_detail
