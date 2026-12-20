// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/layout.hpp"

namespace pj_drone::ardupilot_new {

class Collector;

/// A read-only view of the log's bytes (usually a memory-mapped file). Never owned by the library.
struct ByteSpan {
  const uint8_t* data = nullptr;
  size_t size = 0;
};

/// How a walk over the log ended. A cancelled, stopped or failed walk still returns everything gathered up to that
/// point.
///  kCancelled  the progress callback said stop
///  kStopped    a collector asked to end the walk (Action::kStop); what the walk learns about the log as a whole
///              (PrescanResult, what the collectors gathered) is then only what came before
///  kFailed     a collector could not go on (Action::kFail), e.g. decode's sink refused a row
enum class Status { kOk, kCancelled, kStopped, kFailed };

/// Called with the byte position and the log size; return false to cancel.
using ProgressFn = std::function<bool(size_t pos, size_t total)>;

/// How a walk ended and what it learned about the log's framing.
struct WalkResult {
  Status status = Status::kOk;
  ByteSpan log;                        // the log that was walked
  std::vector<MessageLayout> layouts;  // the definition in force for each id, in the order the log defines them
  uint64_t rows = 0;                   // packets read as rows (FMT excluded)
  uint64_t skipped_bytes = 0;          // bytes passed over while looking for the next packet header
  uint32_t fmt_conflicts = 0;  // valid FMT rows that define an id again, differently; the first definition stays
  uint32_t fmt_errors = 0;     // FMT rows that give no layout (a format character the log format lacks)
};

/// Walks the log once and hands every row to the collectors that want its message.
///
/// The walk finds each packet header and steps over corrupt bytes one at a time until the next header. The first FMT
/// row of an id that gives a layout defines it for the rest of the walk; when it does, every collector is asked, in
/// list order, whether it wants() the rows of that layout. A FMT row with a format character the log format does not
/// define gives no layout and is not trusted for the packet length either: until a valid FMT row for the id arrives,
/// its packets are stepped over byte by byte, like corrupt bytes. A row whose packet is shorter than its layout's
/// fields is not delivered either.
///
/// The walk ends early when the progress callback returns false (kCancelled) or a collector returns Action::kStop
/// (kStopped) or Action::kFail (kFailed). Every collector's finish() is called in any case.
WalkResult walk(ByteSpan log, const std::vector<Collector*>& collectors, const ProgressFn& progress = {});

}  // namespace pj_drone::ardupilot_new
