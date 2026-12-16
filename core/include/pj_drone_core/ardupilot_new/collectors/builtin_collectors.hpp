// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot_new/collector.hpp"
#include "pj_drone_core/ardupilot_new/common/embedded_file.hpp"
#include "pj_drone_core/ardupilot_new/common/mode_table.hpp"

namespace pj_drone::ardupilot_new {

struct Parameter {
  std::string name;
  double value = 0.0;
};

struct LogMessage {
  int64_t timestamp_ns = 0;  // boot clock, or UTC with ExtractOptions::use_gps_time
  std::string message;
  int severity = -1;  // MAV_SEVERITY (0 emergency .. 7 debug) when the MSG message carries a Severity field, else -1

  /// Seconds since the clock's zero. The log's clock ticks in microseconds, so this loses nothing.
  double seconds() const {
    return static_cast<double>(timestamp_ns / 1000) * 1e-6;
  }
};

/// One ARM row of the log: the arming state after the change.
struct ArmChange {
  int64_t timestamp_ns = 0;
  bool armed = false;   // the log's "ArmState"
  uint32_t checks = 0;  // "ArmChecks": the arming-check bitmask in force
  bool forced = false;  // "Forced": armed or disarmed by force, bypassing the checks
  int method = -1;      // "Method": what triggered the change (AP_Arming::Method); -1 when the log has none
};

/// One MODE row of the log with its resolved name.
struct ModeChange {
  int64_t timestamp_ns = 0;
  int mode = 0;
  int reason = -1;   // the log's "Rsn" field; -1 when the message has none
  std::string name;  // modeLabel() of `mode` for the vehicle the log turned out to come from
};

/// Which of the built-in collections to gather. OR them together.
enum class Want : uint32_t {
  kNone = 0,
  kParameters = 1,  // PARM: the last value of every parameter
  kFiles = 2,       // FILE: the embedded files, as chunk positions (the content stays in the log)
  kMessages = 4,    // MSG
  kArm = 8,         // ARM
  kModes = 16,      // MODE, named for the log's vehicle
};
constexpr Want operator|(Want a, Want b) {
  return static_cast<Want>(static_cast<uint32_t>(a) | static_cast<uint32_t>(b));
}
constexpr bool has(Want set, Want flag) {
  return (static_cast<uint32_t>(set) & static_cast<uint32_t>(flag)) != 0;
}

/// What the built-in collectors work from.
struct CollectOptions {
  Want want = Want::kNone;
  bool use_gps_time = false;     // timestamps in UTC when the log has a valid GPS time, else the boot clock
  ModeOverrides mode_overrides;  // complete mode enums for naming MODE rows; the first one matching the log wins
};

/// What the built-in collections gathered. A collection that was not asked for is empty.
struct Extracted {
  std::vector<Parameter> parameters;     // in the order the log first names them
  std::vector<EmbeddedFile> files;       // by name
  std::vector<LogMessage> messages;      // log order
  std::vector<ArmChange> arm_changes;    // log order
  std::vector<ModeChange> mode_changes;  // log order
};

/// The collectors behind Want. extract() uses them; so can a caller that runs its own walk, with decode():
///
///   BuiltinCollectors builtin(Want::kMessages | Want::kArm, options);
///   decode(log, info, decode_options, sink, builtin.collectors());
///   Extracted data = builtin.take();
class BuiltinCollectors {
 public:
  explicit BuiltinCollectors(const CollectOptions& options);
  ~BuiltinCollectors();
  BuiltinCollectors(const BuiltinCollectors&) = delete;
  BuiltinCollectors& operator=(const BuiltinCollectors&) = delete;

  /// To pass to the walk; they stay owned by this object.
  const std::vector<Collector*>& collectors() const {
    return pointers_;
  }

  /// The collections, once the walk has finished them. Empties this object.
  Extracted take();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::vector<Collector*> pointers_;
};

}  // namespace pj_drone::ardupilot_new
