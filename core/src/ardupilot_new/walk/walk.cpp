// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

#include <array>
#include <deque>
#include <optional>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/le.hpp"

namespace pj_drone::ardupilot_new {

namespace {

constexpr uint8_t kHeadByte1 = 0xA3;
constexpr uint8_t kHeadByte2 = 0x95;
constexpr uint8_t kFmtMsgId = 128;

class Walker {
 public:
  Walker(ByteSpan log, const std::vector<Collector*>& collectors) : log_(log), collectors_(collectors) {}

  WalkResult run(const ProgressFn& progress) {
    WalkResult result;
    result.log = log_;
    result.status = loop(progress, result);
    for (const MessageLayout& layout : layouts_) {
      result.layouts.push_back(layout);
    }
    for (Collector* collector : collectors_) {
      collector->finish(result);
    }
    return result;
  }

 private:
  Status loop(const ProgressFn& progress, WalkResult& result) {
    const uint8_t* const data = log_.data;
    const size_t size = log_.size;
    const size_t report_step = size / 100 + 1;
    size_t next_report = 0;
    size_t pos = 0;

    while (pos + 3 <= size) {
      if (data[pos] != kHeadByte1 || data[pos + 1] != kHeadByte2) {
        pos++;
        result.skipped_bytes++;
        continue;
      }

      const uint8_t msgid = data[pos + 2];
      if (msgid == kFmtMsgId) {
        if (pos + 3 + kFmtPayloadLen > size) {
          break;
        }
        onFmt(data + pos + 3, result);
        pos += 3 + kFmtPayloadLen;
      } else {
        const size_t length = packet_length_[msgid];
        if (length < 3 || pos + length > size) {
          pos++;
          result.skipped_bytes++;
          continue;
        }
        const Status status = onPacket(msgid, data + pos + 3, length - 3, pos + 3, result);
        if (status != Status::kOk) {
          return status;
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

  /// The first FMT row of an id that gives a layout defines it; a later one only counts as a
  /// conflict when it differs. An FMT row without a layout only counts as an error: its length is
  /// not trusted, so packets of that id are not framed until a valid FMT row arrives.
  void onFmt(const uint8_t* payload, WalkResult& result) {
    const uint8_t id = payload[0];
    std::optional<MessageLayout> layout = layoutFromFmt(payload);
    if (!layout) {
      result.fmt_errors++;
      return;
    }
    if (current_[id] != nullptr) {
      if (!layout->sameDefinition(*current_[id])) {
        result.fmt_conflicts++;
      }
      return;
    }
    packet_length_[id] = payload[1];  // the length of the layout in force
    const MessageLayout& stored = layouts_.emplace_back(std::move(*layout));
    current_[id] = &stored;
    for (Collector* collector : collectors_) {
      if (collector->wants(stored)) {
        subscribers_[id].push_back(collector);
      }
    }
  }

  Status onPacket(uint8_t id, const uint8_t* payload, size_t payload_len, size_t log_position, WalkResult& result) {
    const MessageLayout* layout = current_[id];
    if (layout == nullptr || layout->payload_size > payload_len) {
      return Status::kOk;  // no layout, or one whose fields do not fit its own packet
    }
    result.rows++;
    std::vector<Collector*>& subs_list = subscribers_[id];
    if (subs_list.empty()) {
      return Status::kOk;
    }

    std::optional<int64_t> time_ns;
    if (layout->time_field >= 0) {
      const FieldLayout& field = layout->fields[static_cast<size_t>(layout->time_field)];
      time_ns = static_cast<int64_t>(detail::readLe<uint64_t>(payload + field.offset) * 1000U);
    }
    const RowView row(*layout, payload, log_position, time_ns);
    for (size_t i = 0; i < subs_list.size();) {
      switch (subs_list[i]->onRow(row)) {
        case Action::kContinue:
          i++;
          break;
        case Action::kUnsubscribe:
          subs_list.erase(subs_list.begin() + static_cast<std::ptrdiff_t>(i));
          break;
        case Action::kStop:
          return Status::kStopped;
        case Action::kFail:
          return Status::kFailed;
      }
    }
    return Status::kOk;
  }

  ByteSpan log_;
  const std::vector<Collector*>& collectors_;
  uint8_t packet_length_[256] = {};    // 0 = id not defined; a valid packet is at least its 3-byte header
  std::deque<MessageLayout> layouts_;  // a deque: a layout handed to a collector never moves
  std::array<const MessageLayout*, 256> current_{};
  std::array<std::vector<Collector*>, 256> subscribers_;
};

}  // namespace

WalkResult walk(ByteSpan log, const std::vector<Collector*>& collectors, const ProgressFn& progress) {
  return Walker(log, collectors).run(progress);
}

}  // namespace pj_drone::ardupilot_new
