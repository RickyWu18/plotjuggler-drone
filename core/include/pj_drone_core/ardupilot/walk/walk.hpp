// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "pj_drone_core/ardupilot/walk/layout.hpp"

namespace pj_drone::ardupilot {

class Collector;

struct ByteSpan {
  const uint8_t* data = nullptr;
  size_t size = 0;
};

// A walk that does not end kOk still returns everything gathered up to that point.
enum class Status { kOk, kCancelled, kStopped, kFailed };

using ProgressFn = std::function<bool(size_t pos, size_t total)>;  // return false to cancel

struct WalkResult {
  Status status = Status::kOk;
  ByteSpan log;
  std::vector<MessageLayout> layouts;
  uint64_t rows = 0;
  uint64_t skipped_bytes = 0;
  uint32_t fmt_conflicts = 0;  // a redefinition of an id; the first definition stays
  uint32_t fmt_errors = 0;
};

// The first valid FMT of an id wins. A FMT with an unknown format character is not trusted for the packet length
// either, so that id's packets are skipped byte by byte like corrupt data until a valid FMT arrives.
// Every collector's finish() runs, even after a cancel, stop or failure.
WalkResult walk(ByteSpan log, const std::vector<Collector*>& collectors, const ProgressFn& progress = {});

}  // namespace pj_drone::ardupilot
