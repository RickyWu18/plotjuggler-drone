// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

namespace pj_drone::ardupilot_new {

/// A read-only view of the log's bytes (usually a memory-mapped file). Never owned by the library.
struct ByteSpan {
  const uint8_t* data = nullptr;
  size_t size = 0;
};

/// How a walk over the log ended. A cancelled or stopped walk still returns everything gathered up to that point.
///  kCancelled  the progress callback said stop
///  kSinkError  the sink refused a row (decode)
///  kStopped    a collector asked to end the walk (Action::kStopAll); what the walk learns about the log as a whole
///              (LogInfo) is then only what came before
enum class Status { kOk, kCancelled, kSinkError, kStopped };

/// Called with the byte position and the log size; return false to cancel.
using ProgressFn = std::function<bool(size_t pos, size_t total)>;

struct ScanOptions {
  ProgressFn progress;
};

/// The native type of a field's value. A field with a unit multiplier other than 1 is delivered as kFloat64.
enum class ValueType { kInt8, kUint8, kInt16, kUint16, kInt32, kUint32, kInt64, kUint64, kFloat32, kFloat64, kString };

}  // namespace pj_drone::ardupilot_new
