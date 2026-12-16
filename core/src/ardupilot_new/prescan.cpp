// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/prescan.hpp"

#include "common/prescanner.hpp"
#include "common/walker.hpp"

namespace pj_drone::ardupilot_new {

LogInfo prescan(ByteSpan log, const ScanOptions& options) {
  detail::Prescanner scanner;
  uint64_t skipped_bytes = 0;
  const Status status = detail::walk(log, scanner, options.progress, skipped_bytes);
  return scanner.finish(status, skipped_bytes);
}

}  // namespace pj_drone::ardupilot_new
