// SPDX-License-Identifier: MIT

#include "pj_drone_core/mavlink/decoder.hpp"

#include <cstring>
#include <unordered_map>

#include "mavlink_all.hpp"

namespace pj_drone::mavlink {

namespace {

// Indexed by MAVLINK_TYPE_* (0=CHAR, 1=UINT8, 2=INT8, 3=UINT16, 4=INT16, 5=UINT32, 6=INT32, 7=UINT64, 8=INT64,
// 9=FLOAT, 10=DOUBLE).
constexpr uint8_t kTypeSize[11] = {1, 1, 1, 2, 2, 4, 4, 8, 8, 4, 8};

ValueType toValueType(uint8_t mavlink_type) {
  switch (mavlink_type) {
    case MAVLINK_TYPE_UINT8_T:
      return ValueType::kUint8;
    case MAVLINK_TYPE_INT8_T:
      return ValueType::kInt8;
    case MAVLINK_TYPE_UINT16_T:
      return ValueType::kUint16;
    case MAVLINK_TYPE_INT16_T:
      return ValueType::kInt16;
    case MAVLINK_TYPE_UINT32_T:
      return ValueType::kUint32;
    case MAVLINK_TYPE_INT32_T:
      return ValueType::kInt32;
    case MAVLINK_TYPE_UINT64_T:
      return ValueType::kUint64;
    case MAVLINK_TYPE_INT64_T:
      return ValueType::kInt64;
    case MAVLINK_TYPE_FLOAT:
      return ValueType::kFloat32;
    default:
      return ValueType::kFloat64;
  }
}

template <typename T>
T load(const char* payload, unsigned offset) {
  T v;
  std::memcpy(&v, payload + offset, sizeof(T));
  return v;
}

Value readValue(uint8_t mavlink_type, const char* payload, unsigned offset) {
  switch (mavlink_type) {
    case MAVLINK_TYPE_UINT8_T:
      return load<uint8_t>(payload, offset);
    case MAVLINK_TYPE_INT8_T:
      return load<int8_t>(payload, offset);
    case MAVLINK_TYPE_UINT16_T:
      return load<uint16_t>(payload, offset);
    case MAVLINK_TYPE_INT16_T:
      return load<int16_t>(payload, offset);
    case MAVLINK_TYPE_UINT32_T:
      return load<uint32_t>(payload, offset);
    case MAVLINK_TYPE_INT32_T:
      return load<int32_t>(payload, offset);
    case MAVLINK_TYPE_UINT64_T:
      return load<uint64_t>(payload, offset);
    case MAVLINK_TYPE_INT64_T:
      return load<int64_t>(payload, offset);
    case MAVLINK_TYPE_FLOAT:
      return load<float>(payload, offset);
    default:
      return load<double>(payload, offset);
  }
}

std::shared_ptr<const Schema> buildSchema(const mavlink_message_info_t& info) {
  auto schema = std::make_shared<Schema>();
  for (unsigned i = 0; i < info.num_fields; ++i) {
    const mavlink_field_info_t& f = info.fields[i];
    if (f.type == MAVLINK_TYPE_CHAR) {
      continue;
    }
    const unsigned count = (f.array_length > 0) ? f.array_length : 1;
    for (unsigned j = 0; j < count; ++j) {
      std::string name = f.name;
      if (f.array_length > 0) {
        name += "." + std::to_string(j);
      }
      schema->push_back({std::move(name), toValueType(static_cast<uint8_t>(f.type))});
    }
  }
  return schema;
}

}  // namespace

struct StreamParser::Impl {
  // Framing state owned by this parser. mavlink_parse_char() would keep it in the library's per-channel static
  // arrays, shared by every parser in the module, so two streams parsed at once would corrupt each other's frames.
  mavlink_message_t rx_buffer{};
  mavlink_status_t rx_status{};
  // Copies of the last complete frame and of the status at that point, written by mavlink_frame_char_buffer().
  mavlink_message_t msg{};
  mavlink_status_t msg_status{};
  std::unordered_map<uint32_t, std::shared_ptr<const Schema>> schemas;

  // mavlink_parse_char() on this parser's own buffers: a frame with a bad CRC or signature is dropped, and a STX byte
  // that ended it starts the next frame.
  bool parseChar(uint8_t c) {
    const uint8_t result = mavlink_frame_char_buffer(&rx_buffer, &rx_status, c, &msg, &msg_status);
    if (result == MAVLINK_FRAMING_BAD_CRC || result == MAVLINK_FRAMING_BAD_SIGNATURE) {
      _mav_parse_error(&rx_status);
      rx_status.msg_received = MAVLINK_FRAMING_INCOMPLETE;
      rx_status.parse_state = MAVLINK_PARSE_STATE_IDLE;
      if (c == MAVLINK_STX) {
        rx_status.parse_state = MAVLINK_PARSE_STATE_GOT_STX;
        rx_buffer.len = 0;
        mavlink_start_checksum(&rx_buffer);
      }
      return false;
    }
    return result == MAVLINK_FRAMING_OK;
  }

  void decode(std::vector<Message>& out) {
    const mavlink_message_info_t* info = mavlink_get_message_info(&msg);
    if (info == nullptr) {
      return;
    }
    const char* payload = _MAV_PAYLOAD(&msg);

    Message m;
    m.sysid = msg.sysid;
    m.compid = msg.compid;
    m.msgid = msg.msgid;
    m.topic = "mav/" + std::to_string(msg.sysid) + "." + std::to_string(msg.compid) + "/" + info->name;

    auto& schema = schemas[msg.msgid];
    if (!schema) {
      schema = buildSchema(*info);
    }
    m.schema = schema;

    m.values.reserve(schema->size());
    for (unsigned i = 0; i < info->num_fields; ++i) {
      const mavlink_field_info_t& f = info->fields[i];
      if (f.type == MAVLINK_TYPE_CHAR) {
        continue;
      }
      const unsigned count = (f.array_length > 0) ? f.array_length : 1;
      const unsigned elem_size = kTypeSize[static_cast<uint8_t>(f.type)];
      for (unsigned j = 0; j < count; ++j) {
        m.values.push_back(readValue(static_cast<uint8_t>(f.type), payload, f.wire_offset + j * elem_size));
      }
    }
    out.push_back(std::move(m));
  }
};

StreamParser::StreamParser() : impl_(std::make_unique<Impl>()) {}
StreamParser::~StreamParser() = default;

void StreamParser::reset() {
  impl_->rx_buffer = {};
  impl_->rx_status = {};
  impl_->msg = {};
  impl_->msg_status = {};
}

void StreamParser::feed(const uint8_t* data, size_t size, std::vector<Message>& out) {
  for (size_t i = 0; i < size; ++i) {
    if (impl_->parseChar(data[i])) {
      impl_->decode(out);
    }
  }
}

}  // namespace pj_drone::mavlink
