// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <pj_base/sdk/data_source_patterns.hpp>
#include <string>
#include <vector>

#include "arrow_batch.hpp"
#include "pj_drone_core/ardupilot/topic_sink.hpp"

namespace ardupilot_detail {

// Sends each topic's rows to the host as Arrow batches of kBatchRows rows, and the remainder at finish().
class HostTopicSink : public pj_drone::ardupilot::TopicSink {
 public:
  // Larger batches barely speed up the import but hold more memory.
  static constexpr size_t kBatchRows = 4096;

  explicit HostTopicSink(const PJ::sdk::SourceWriteHostView& host) : host_(host) {}

  size_t declareTopic(const pj_drone::ardupilot::TopicDecl& topic) override;
  bool append(
      size_t topic_id, int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, size_t count) override;

  // Sends the buffered rows; fails without sending after an earlier error.
  bool finish() override;
  const std::string& error() const {
    return error_;
  }

  // Not fatal: after the first refusal no more descriptions are sent.
  const std::string& describeError() const {
    return describe_error_;
  }

 private:
  struct Topic {
    PJ::sdk::TopicHandle handle{};
    std::vector<PJ::sdk::FieldHandle> fields;  // only those the host accepted
    std::vector<size_t> columns;               // fields[i] is fed from values[columns[i]]
    size_t column_count = 0;
    ArrowBatch batch;  // one column per accepted field
  };

  void describe(const Topic& topic, const pj_drone::ardupilot::TopicDecl& decl);
  bool flush(Topic& topic);
  void fail(std::string message);

  const PJ::sdk::SourceWriteHostView& host_;
  std::vector<Topic> topics_;
  std::string error_;
  std::string describe_error_;
};

}  // namespace ardupilot_detail
