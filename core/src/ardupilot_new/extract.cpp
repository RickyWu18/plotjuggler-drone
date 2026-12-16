// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/extract.hpp"

#include <utility>

#include "common/collector_set.hpp"
#include "common/prescanner.hpp"
#include "common/walker.hpp"

namespace pj_drone::ardupilot_new {

namespace {

/// The visitor of an extract() walk: the prescan's own visitor, plus the collectors fed from the same rows.
class Extractor {
 public:
  Extractor(ByteSpan log, detail::CollectorSet& collectors) : log_(log), collectors_(collectors) {}

  bool onFmt(const uint8_t* payload) {
    const bool adopted = prescanner_.onFmt(payload);
    if (adopted) {
      collectors_.bind(*prescanner_.schema(payload[0]));
    }
    return adopted;
  }

  bool onPacket(uint8_t id, const uint8_t* payload, size_t payload_len) {
    prescanner_.onPacket(id, payload, payload_len);
    const MessageSchema& schema = *prescanner_.schema(id);
    if (schema.payload_size > payload_len) {
      return true;  // a corrupt definition: no row
    }

    // The time of a row without a TimeUS is the one of the last data row that had it.
    int64_t timestamp_ns = last_timestamp_ns_;
    if (schema.time_field >= 0) {
      const FieldSchema& field = schema.fields[static_cast<size_t>(schema.time_field)];
      timestamp_ns = static_cast<int64_t>(detail::readLe<uint64_t>(payload + field.offset) * 1000U);
      if (schema.role == MessageRole::kData) {
        last_timestamp_ns_ = timestamp_ns;
      }
    }
    if (!collectors_.subscribed(id)) {
      return true;
    }
    return collectors_.dispatch(RowView(schema, payload, static_cast<size_t>(payload - log_.data), timestamp_ns));
  }

  LogInfo finish(Status status, uint64_t skipped_bytes) {
    return prescanner_.finish(status, skipped_bytes);
  }

 private:
  ByteSpan log_;
  detail::CollectorSet& collectors_;
  detail::Prescanner prescanner_;
  int64_t last_timestamp_ns_ = 0;
};

}  // namespace

ExtractResult extract(ByteSpan log, const ExtractOptions& options, const std::vector<Collector*>& custom) {
  BuiltinCollectors builtin(options);
  std::vector<Collector*> all = builtin.collectors();
  all.insert(all.end(), custom.begin(), custom.end());

  detail::CollectorSet collectors(std::move(all));
  Extractor extractor(log, collectors);
  uint64_t skipped_bytes = 0;
  const Status status = detail::walk(log, extractor, options.progress, skipped_bytes);

  ExtractResult result;
  result.info = extractor.finish(status, skipped_bytes);
  collectors.finish(result.info, log);
  result.data = builtin.take();
  return result;
}

}  // namespace pj_drone::ardupilot_new
