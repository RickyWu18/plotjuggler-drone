// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>

#include "pj_drone_core/ardupilot_new/common/schema.hpp"  // kFmtPayloadLen
#include "pj_drone_core/ardupilot_new/common/types.hpp"

namespace pj_drone::ardupilot_new::detail {

constexpr uint8_t kHeadByte1 = 0xA3;
constexpr uint8_t kHeadByte2 = 0x95;
constexpr uint8_t kFmtMsgId = 128;

/// The one loop that frames a log: finds each packet header, keeps the length table the FMT rows define and hands
/// every packet to the visitor. A header that does not fit (unknown id, impossible length, a packet running past the
/// end) is stepped over one byte at a time until the next header. Prescan, decode and extract are all visitors.
///
///   bool onFmt(const uint8_t* payload86);  // true: adopt the definition's length for framing
///   bool onPacket(uint8_t id, const uint8_t* payload, size_t payload_len);  // every non-FMT packet of a known id;
///                                                                         // false stops the walk (kStopped)
///
/// `skipped_bytes` counts the bytes passed over while resyncing. Returns kCancelled when `progress` says so.
template <class Visitor>
Status walk(ByteSpan log, Visitor& visitor, const ProgressFn& progress, uint64_t& skipped_bytes) {
  uint8_t packet_length[256] = {};  // 0 = id not defined; a valid packet is at least its 3-byte header
  const uint8_t* const data = log.data;
  const size_t size = log.size;
  const size_t report_step = size / 100 + 1;
  size_t next_report = 0;
  size_t pos = 0;

  while (pos + 3 <= size) {
    if (data[pos] != kHeadByte1 || data[pos + 1] != kHeadByte2) {
      pos++;
      skipped_bytes++;
      continue;
    }

    const uint8_t msgid = data[pos + 2];
    if (msgid == kFmtMsgId) {
      if (pos + 3 + kFmtPayloadLen > size) {
        break;
      }
      const uint8_t* payload = data + pos + 3;
      pos += 3 + kFmtPayloadLen;
      if (visitor.onFmt(payload)) {
        packet_length[payload[0]] = payload[1];
      }
    } else {
      const size_t length = packet_length[msgid];
      if (length < 3 || pos + length > size) {
        pos++;
        skipped_bytes++;
        continue;
      }
      if (!visitor.onPacket(msgid, data + pos + 3, length - 3)) {
        return Status::kStopped;
      }
      pos += length;
    }

    if (progress && pos >= next_report) {
      next_report = pos + report_step;
      if (!progress(pos, size)) {
        return Status::kCancelled;
      }
    }
  }
  return Status::kOk;
}

}  // namespace pj_drone::ardupilot_new::detail
