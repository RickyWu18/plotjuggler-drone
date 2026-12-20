// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/prescan.hpp"

#include "pj_drone_core/ardupilot_new/collectors/gps_offset_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace pj_drone::ardupilot_new {

PrescanResult prescan(ByteSpan log, const ScanOptions& options) {
  MessageInfoCollector messages;
  VehicleCollector vehicle;
  GpsOffsetCollector gps;
  const WalkResult walked = walk(log, {&messages, &vehicle, &gps}, options.progress);

  PrescanResult result;
  result.status = walked.status;
  result.vehicle = vehicle.info();
  result.gps_offset_ns = gps.offset();
  result.rows = walked.rows;
  result.skipped_bytes = walked.skipped_bytes;
  result.fmt_conflicts = walked.fmt_conflicts;
  result.fmt_errors = walked.fmt_errors;
  for (const MessageLayout& layout : walked.layouts) {
    result.add(messages.info(layout));
  }
  return result;
}

}  // namespace pj_drone::ardupilot_new
