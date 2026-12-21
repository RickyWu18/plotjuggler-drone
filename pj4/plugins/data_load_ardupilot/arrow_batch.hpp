// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <pj_base/sdk/arrow.hpp>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/walk/format.hpp"
#include "pj_drone_core/ardupilot/walk/value_codec.hpp"

namespace ardupilot_detail {

struct BatchColumn {
  std::string name;
  pj_drone::ardupilot::ValueType type = pj_drone::ardupilot::ValueType::kFloat64;
};

struct ArrowBatchData;

/// Buffers up to max_rows rows of one topic as a single-batch Arrow C stream: an int64 ns timestamp column, then one
/// column per BatchColumn. No nulls.
class ArrowBatch {
 public:
  /// The host reads this column as the row time, not as a field.
  static constexpr const char* kTimestampColumn = "__timestamp_ns";

  ArrowBatch(std::vector<BatchColumn> columns, size_t max_rows);
  ~ArrowBatch();
  ArrowBatch(ArrowBatch&&) noexcept;
  ArrowBatch& operator=(ArrowBatch&&) noexcept;
  ArrowBatch(const ArrowBatch&) = delete;
  ArrowBatch& operator=(const ArrowBatch&) = delete;

  /// Column i takes values[source_columns[i]] converted to its type (a string reads as 0, a number as "").
  /// Returns true when the batch is full and must be taken before the next row.
  [[nodiscard]] bool addRow(
      int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, const std::vector<size_t>& source_columns);

  [[nodiscard]] bool empty() const;

  /// Moves the buffered rows into a stream that owns them and starts an empty batch.
  [[nodiscard]] PJ::sdk::ArrowStreamHolder takeStream();

 private:
  std::shared_ptr<const std::vector<BatchColumn>> columns_;  // shared with each taken batch
  size_t max_rows_;
  std::unique_ptr<ArrowBatchData> data_;
};

}  // namespace ardupilot_detail
