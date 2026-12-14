// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/parser.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <map>
#include <utility>

#include "pj_drone_core/util/sha256.hpp"

namespace pj_drone::ardupilot {

namespace {

constexpr uint8_t kHeadByte1 = 0xA3;
constexpr uint8_t kHeadByte2 = 0x95;
constexpr uint8_t kFmtMsgId = 128;
constexpr char kInstanceUnitId = '#';  // FMTU unit id ArduPilot gives a message's instance column
constexpr size_t kFmtPayloadLen = 86;

// Files whose assembled extent is larger than this are not indexed. Nothing is allocated for them any more;
// the limit only keeps absurd offsets out of the file list.
constexpr size_t kMaxEmbeddedFileSize = size_t{256} * 1024 * 1024;

template <typename T>
T readLe(const uint8_t* p) {
  T v;
  std::memcpy(&v, p, sizeof(T));
  return v;
}

std::string readCString(const uint8_t* p, size_t max_len) {
  const char* s = reinterpret_cast<const char*>(p);
  return std::string(s, strnlen(s, max_len));
}

}  // namespace

Parser::Parser(const uint8_t* data, size_t length, ParserOptions options, SampleSink* sink)
    : data_(data), length_(length), options_(std::move(options)), sink_(sink) {
  // Seed built-in multiplier table so scaling works before MULT packets arrive
  mult_table_['?'] = 1.0;
  mult_table_['-'] = 1.0;  // "no units" — treat as identity rather than zero
  mult_table_['0'] = 1.0;
  mult_table_['A'] = 1e-1;
  mult_table_['B'] = 1e-2;
  mult_table_['C'] = 1e-3;
  mult_table_['D'] = 1e-4;
  mult_table_['E'] = 1e-5;
  mult_table_['F'] = 1e-6;
  mult_table_['G'] = 1e-7;
  mult_table_['I'] = 1e-9;
  mult_table_['1'] = 1e1;
  mult_table_['2'] = 1e2;
  mult_table_['!'] = 3.6;
  mult_table_['/'] = 3600.0;

  if (options_.apply_gps_time) {
    gps_offset_ns_ = findGpsOffsetNs(data_, length_).value_or(0);
  }

  parse();
}

void Parser::parse() {
  const bool completed = parseSinglePass();
  // What was read before a cancel is kept, so the buffered MODE rows are written then too; after a sink error the
  // sink has refused data and gets no more.
  if (result_ != Result::kSinkError &&
      !deferred_modes_.flush(sink_, vehicle(), options_.mode_overrides, total_samples_)) {
    result_ = Result::kSinkError;
  }
  if (sink_ && result_ != Result::kSinkError) {
    log_metadata_ = chooseLogMetadata(options_.log_metadata, vehicle().type);
    if (log_metadata_) {
      deferred_descriptions_.flush(*sink_, *log_metadata_);
    }
  }
  if (!completed || result_ == Result::kSinkError) {
    return;
  }
  if (options_.load_files) {
    indexEmbeddedFiles();
  }
}

std::vector<FieldSpec> Parser::buildFieldSpecs(const MessageDef& def) const {
  std::vector<FieldSpec> specs;
  specs.reserve(def.delivered_idx.size());
  for (const size_t idx : def.delivered_idx) {
    const FieldDef& f = def.fields[idx];
    FieldSpec spec;
    spec.name = f.label;
    spec.type = f.type;
    if (f.unit_id != '?' && f.unit_id != '-') {
      const auto uit = unit_table_.find(f.unit_id);
      if (uit != unit_table_.end()) {
        spec.unit = uit->second;
      }
    }
    specs.push_back(std::move(spec));
  }
  if (def.mode_idx >= 0) {
    specs.push_back({"ModeName", ValueType::kString, ""});
  }
  return specs;
}

void Parser::finalizeDef(MessageDef& def) {
  def.finalized = true;

  const bool is_special =
      (def.msg_type == unit_msg_type_ || def.msg_type == mult_msg_type_ || def.msg_type == fmtu_msg_type_ ||
       def.msg_type == file_msg_type_);

  // Cache mult_val on every field so the decode hot-path needs no map lookup
  for (auto& field : def.fields) {
    if (field.is_string) {
      field.type = ValueType::kString;  // never scaled: mult_val / scaled keep their defaults
      continue;
    }
    if (field.mult_id == '?') {
      switch (field.fmt_char) {
        case 'c':
        case 'C':
          field.mult_val = 1e-2;
          break;
        case 'e':
        case 'E':
          field.mult_val = 1e-4;
          break;
        case 'L':
          field.mult_val = 1e-7;
          break;
        default:
          field.mult_val = 1.0;
          break;
      }
    } else if (field.mult_id == '-') {
      field.mult_val = 1.0;
    } else {
      const auto it = mult_table_.find(field.mult_id);
      field.mult_val = (it != mult_table_.end() && it->second != 0.0) ? it->second : 1.0;
    }
    field.scaled = field.mult_val != 1.0;
    field.type = field.scaled ? ValueType::kFloat64 : nativeType(field.fmt_char);
  }

  if (is_special) {
    return;
  }

  if (def.timestamp_idx >= 0 && static_cast<size_t>(def.timestamp_idx) >= def.fields.size()) {
    def.timestamp_idx = -1;
  }

  def.delivered_idx.clear();
  for (size_t i = 0; i < def.fields.size(); i++) {
    const FieldDef& f = def.fields[i];
    if (!f.is_array) {
      def.delivered_idx.push_back(i);
    }

    // The instance column is the one FMTU gives the "#" unit id. FMTU may come after the first data packet
    // (the group is declared now, so it cannot be waited for), hence the label as a fallback.
    const bool is_instance_label = f.label == "I" || f.label == "Instance" || f.label == "Inst";
    if (def.instance_idx < 0 && (f.unit_id == kInstanceUnitId || is_instance_label) &&
        (f.fmt_char == 'B' || f.fmt_char == 'M')) {
      def.instance_idx = static_cast<int>(i);
    }
  }

  // Init stats entry
  def.stats_idx = static_cast<int>(stats_.size());
  stats_.push_back({def.name, 0});

  // Non-instance messages get their group up front; instance messages on first encounter.
  if (sink_ && def.instance_idx < 0) {
    auto specs = buildFieldSpecs(def);
    series_count_ += specs.size();
    def.group = sink_->declareGroup(def.name, specs);
    deferred_descriptions_.add(def.group, def.name, std::move(specs));
  }
}

bool Parser::parseSinglePass() {
  size_t pos = 0;
  int last_percent = -1;

  while (pos + 3 <= length_) {
    if (data_[pos] != kHeadByte1 || data_[pos + 1] != kHeadByte2) {
      pos++;
      continue;
    }

    const uint8_t msgid = data_[pos + 2];
    pos += 3;

    if (msgid == kFmtMsgId) {
      if (pos + kFmtPayloadLen > length_) {
        break;
      }

      MessageDef def = buildMessageDef(data_ + pos);
      pos += kFmtPayloadLen;

      const uint8_t mtype = def.msg_type;
      fmt_table_[mtype] = std::move(def);
      fmt_valid_[mtype] = true;

      const auto& name = fmt_table_[mtype].name;
      if (name == "UNIT") {
        unit_msg_type_ = mtype;
      } else if (name == "MULT") {
        mult_msg_type_ = mtype;
      } else if (name == "FMTU") {
        fmtu_msg_type_ = mtype;
      } else if (name == "FILE") {
        file_msg_type_ = mtype;
      }

      applyPendingFmtu(mtype);
    } else {
      // Corrupt region (unknown id or impossible length): resync on the next header, one byte after this
      // header's first byte, instead of dropping the rest of the log.
      if (!fmt_valid_[msgid] || fmt_table_[msgid].msg_len < 3) {
        pos -= 2;
        continue;
      }

      MessageDef& def = fmt_table_[msgid];
      const size_t payload_len = static_cast<size_t>(def.msg_len) - 3;
      if (pos + payload_len > length_) {
        pos -= 2;
        continue;
      }

      const uint8_t* payload = data_ + pos;
      pos += payload_len;

      // A definition whose fields do not fit its own declared length is corrupt: decoding it would read
      // past the packet.
      if (def.payload_size <= payload_len) {
        const int id = msgid;
        if (id == unit_msg_type_) {
          parseUnitPacket(payload, def);
        } else if (id == mult_msg_type_) {
          parseMultPacket(payload, def);
        } else if (id == fmtu_msg_type_) {
          parseFmtuPacket(payload, def);
        } else if (id == file_msg_type_) {
          if (options_.load_files) {
            parseFilePacket(payload, def);
          }
        } else {
          if (!def.finalized) {
            finalizeDef(def);
          }
          if (!parseDataPacket(payload, def)) {
            result_ = Result::kSinkError;
            return false;
          }
        }
      }
    }

    if (options_.progress) {
      const int pct = static_cast<int>(100.0 * static_cast<double>(pos) / static_cast<double>(length_));
      if (pct != last_percent) {
        last_percent = pct;
        if (!options_.progress(pos, length_)) {
          result_ = Result::kCancelled;
          return false;
        }
      }
    }
  }

  return true;
}

Parser::MessageDef Parser::buildMessageDef(const uint8_t* payload86) {
  MessageDef def;
  def.msg_type = payload86[0];
  def.msg_len = payload86[1];
  def.name = readCString(payload86 + 2, 4);

  const char* fmt_buf = reinterpret_cast<const char*>(payload86 + 6);
  const char* labels_buf = reinterpret_cast<const char*>(payload86 + 22);
  const auto labels = splitLabels(labels_buf, 64);

  size_t offset = 0;
  for (size_t i = 0; i < kMaxFields && fmt_buf[i] != '\0'; i++) {
    const char c = fmt_buf[i];
    FieldDef field;
    field.fmt_char = c;
    field.byte_size = fieldByteSize(c);
    field.offset = offset;
    field.is_string = isStringField(c);
    field.is_array = isArrayField(c);
    if (i < labels.size()) {
      field.label = labels[i];
    }

    if (c == 'Q' && field.label == "TimeUS") {
      def.timestamp_idx = static_cast<int>(i);
    }

    if (def.name == "MODE" && field.label == "Mode" && (c == 'B' || c == 'M')) {
      def.mode_idx = static_cast<int>(i);
    }
    if (def.name == "MODE" && field.label == "Rsn" && (c == 'B' || c == 'M')) {
      def.mode_reason_idx = static_cast<int>(i);
    }
    if (def.name == "MSG") {
      if (field.label == "Message" && field.is_string && def.msg_text_idx < 0) {
        def.msg_text_idx = static_cast<int>(i);
      } else if (field.label == "Severity" && !field.is_string && !field.is_array) {
        def.msg_severity_idx = static_cast<int>(i);
      }
    }
    if (def.name == "ARM" && !field.is_string && !field.is_array) {
      if (field.label == "ArmState") {
        def.arm.state = static_cast<int>(i);
      } else if (field.label == "ArmChecks") {
        def.arm.checks = static_cast<int>(i);
      } else if (field.label == "Forced") {
        def.arm.forced = static_cast<int>(i);
      } else if (field.label == "Method") {
        def.arm.method = static_cast<int>(i);
      }
    }

    offset += field.byte_size;
    def.fields.push_back(std::move(field));
  }
  def.payload_size = offset;

  return def;
}

size_t Parser::fieldByteSize(char c) {
  switch (c) {
    case 'Q':
    case 'q':
    case 'd':
      return 8;
    case 'f':
    case 'I':
    case 'i':
    case 'L':
    case 'e':
    case 'E':
      return 4;
    case 'H':
    case 'h':
    case 'c':
    case 'C':
    case 'g':
      return 2;
    case 'B':
    case 'M':
    case 'b':
      return 1;
    case 'n':
      return 4;
    case 'N':
      return 16;
    case 'Z':
      return 64;
    case 'a':
      return 64;
    default:
      return 0;
  }
}

bool Parser::isStringField(char c) {
  return c == 'n' || c == 'N' || c == 'Z';
}

bool Parser::isArrayField(char c) {
  return c == 'a';
}

std::vector<std::string> Parser::splitLabels(const char* buf, size_t len) {
  std::vector<std::string> result;
  std::string token;
  for (size_t i = 0; i < len && buf[i] != '\0'; i++) {
    if (buf[i] == ',') {
      result.push_back(token);
      token.clear();
    } else {
      token += buf[i];
    }
  }
  if (!token.empty()) {
    result.push_back(token);
  }
  return result;
}

double Parser::float16ToDouble(uint16_t bits) {
  const uint32_t sign = (bits >> 15) & 0x1U;
  const uint32_t exponent = (bits >> 10) & 0x1FU;
  const uint32_t mantissa = bits & 0x3FFU;

  uint32_t f;
  if (exponent == 0) {
    if (mantissa == 0) {
      f = sign << 31;
    } else {
      int32_t e = 1;
      uint32_t m = mantissa;
      while (!(m & 0x400U)) {
        m <<= 1;
        e--;
      }
      m &= ~0x400U;
      f = (sign << 31) | (static_cast<uint32_t>(e + 127 - 15) << 23) | (m << 13);
    }
  } else if (exponent == 31) {
    f = (sign << 31) | (0xFFU << 23) | (mantissa << 13);
  } else {
    f = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
  }

  float result;
  std::memcpy(&result, &f, 4);
  return static_cast<double>(result);
}

ValueType Parser::nativeType(char fmt_char) {
  switch (fmt_char) {
    case 'Q':
      return ValueType::kUint64;
    case 'q':
      return ValueType::kInt64;
    case 'd':
      return ValueType::kFloat64;
    case 'f':
    case 'g':
      return ValueType::kFloat32;
    case 'I':
    case 'E':
      return ValueType::kUint32;
    case 'i':
    case 'L':
    case 'e':
      return ValueType::kInt32;
    case 'H':
    case 'C':
      return ValueType::kUint16;
    case 'h':
    case 'c':
      return ValueType::kInt16;
    case 'B':
    case 'M':
      return ValueType::kUint8;
    case 'b':
      return ValueType::kInt8;
    default:
      return ValueType::kFloat64;
  }
}

SampleValue Parser::decodeField(const uint8_t* payload, const FieldDef& field) {
  const uint8_t* p = payload + field.offset;
  if (field.is_string) {
    const char* s = reinterpret_cast<const char*>(p);
    return std::string_view(s, strnlen(s, field.byte_size));
  }
  if (field.scaled) {
    return decodeDouble(p, field.fmt_char) * field.mult_val;
  }
  return decodeNative(p, field.fmt_char);
}

SampleValue Parser::decodeNative(const uint8_t* p, char fmt_char) {
  switch (fmt_char) {
    case 'Q':
      return readLe<uint64_t>(p);
    case 'q':
      return readLe<int64_t>(p);
    case 'd':
      return readLe<double>(p);
    case 'f':
      return readLe<float>(p);
    case 'g':
      return static_cast<float>(float16ToDouble(readLe<uint16_t>(p)));
    case 'I':
    case 'E':
      return readLe<uint32_t>(p);
    case 'i':
    case 'L':
    case 'e':
      return readLe<int32_t>(p);
    case 'H':
    case 'C':
      return readLe<uint16_t>(p);
    case 'h':
    case 'c':
      return readLe<int16_t>(p);
    case 'B':
    case 'M':
      return readLe<uint8_t>(p);
    case 'b':
      return readLe<int8_t>(p);
    default:
      return 0.0;
  }
}

double Parser::decodeDouble(const uint8_t* p, char fmt_char) {
  switch (fmt_char) {
    case 'Q':
      return static_cast<double>(readLe<uint64_t>(p));
    case 'q':
      return static_cast<double>(readLe<int64_t>(p));
    case 'd':
      return readLe<double>(p);
    case 'f':
      return static_cast<double>(readLe<float>(p));
    case 'I':
    case 'E':
      return static_cast<double>(readLe<uint32_t>(p));
    case 'i':
    case 'L':
    case 'e':
      return static_cast<double>(readLe<int32_t>(p));
    case 'H':
    case 'C':
      return static_cast<double>(readLe<uint16_t>(p));
    case 'h':
    case 'c':
      return static_cast<double>(readLe<int16_t>(p));
    case 'g':
      return float16ToDouble(readLe<uint16_t>(p));
    case 'B':
    case 'M':
      return static_cast<double>(readLe<uint8_t>(p));
    case 'b':
      return static_cast<double>(readLe<int8_t>(p));
    default:
      return 0.0;
  }
}

bool Parser::parseDataPacket(const uint8_t* payload, MessageDef& def) {
  // Extract PARM name/value before the generic numeric pass skips string fields
  if (def.name == "PARM") {
    std::string parm_name;
    double parm_value = 0.0;
    for (const auto& field : def.fields) {
      if (field.label == "Name" && field.is_string) {
        parm_name = readCString(payload + field.offset, field.byte_size);
      } else if (field.label == "Value" && field.fmt_char == 'f') {
        parm_value = static_cast<double>(readLe<float>(payload + field.offset));
      }
    }
    if (!parm_name.empty()) {
      const auto it = params_index_.find(parm_name);
      if (it != params_index_.end()) {
        params_[it->second].value = parm_value;
      } else {
        params_index_[parm_name] = params_.size();
        params_.push_back({parm_name, parm_value});
      }
    }
  }

  if (def.name == "VER") {
    collectVehicleEvidence(payload, def);
  }

  // Timestamp is read from the raw bytes to keep the full uint64 precision.
  if (def.timestamp_idx >= 0) {
    const auto time_us = readLe<uint64_t>(payload + def.fields[static_cast<size_t>(def.timestamp_idx)].offset);
    last_timestamp_ns_ = static_cast<int64_t>(time_us * 1000U) + gps_offset_ns_;
  }
  const int64_t timestamp_ns = last_timestamp_ns_;

  if (def.name == "MSG") {
    collectMessage(payload, def);
  } else if (def.name == "ARM") {
    collectArm(payload, def);
  }

  if (def.stats_idx >= 0) {
    stats_[static_cast<size_t>(def.stats_idx)].count++;
  }

  if (!sink_) {
    bufferMode(payload, def, kNoGroup, nullptr, 0);
    return true;
  }

  // Resolve the group: fixed for plain messages, per instance for multi-sensor ones.
  size_t group = def.group;
  if (def.instance_idx >= 0) {
    const int instance = payload[def.fields[static_cast<size_t>(def.instance_idx)].offset];
    auto it = def.instance_groups.find(instance);
    if (it == def.instance_groups.end()) {
      auto specs = buildFieldSpecs(def);
      series_count_ += specs.size();
      const std::string name = def.name + "/" + (options_.hash_instance ? "#" : "") + std::to_string(instance);
      it = def.instance_groups.emplace(instance, sink_->declareGroup(name, specs)).first;
      deferred_descriptions_.add(it->second, def.name, std::move(specs));
    }
    group = it->second;
  }

  // Decode every delivered field (array fields are skipped).
  std::array<SampleValue, kMaxFields> values;
  size_t count = 0;
  for (const size_t idx : def.delivered_idx) {
    values[count++] = decodeField(payload, def.fields[idx]);
  }

  // MODE is named once the whole log has been read: the VER / MSG that identify the vehicle can come after it, and
  // one log must not be named by two different rule sets.
  if (def.mode_idx >= 0) {
    bufferMode(payload, def, group, values.data(), count);
    return true;
  }

  total_samples_ += count;
  return sink_->append(group, timestamp_ns, values.data(), count);
}

void Parser::collectMessage(const uint8_t* payload, const MessageDef& def) {
  if (def.msg_text_idx < 0) {
    return;
  }
  const FieldDef& text_field = def.fields[static_cast<size_t>(def.msg_text_idx)];
  std::string text = readCString(payload + text_field.offset, text_field.byte_size);
  if (text.empty()) {
    return;
  }
  int severity = -1;
  if (def.msg_severity_idx >= 0) {
    const FieldDef& field = def.fields[static_cast<size_t>(def.msg_severity_idx)];
    severity = static_cast<int>(decodeDouble(payload + field.offset, field.fmt_char));
  }
  vehicle_detector_.offerMessage(text);
  msg_log_.push_back({lastTimestampNs(), std::move(text), severity});
}

void Parser::collectArm(const uint8_t* payload, const MessageDef& def) {
  if (def.arm.state < 0) {
    return;
  }
  const auto read = [&](int idx) {
    const FieldDef& field = def.fields[static_cast<size_t>(idx)];
    return decodeDouble(payload + field.offset, field.fmt_char);
  };
  ArmChange change;
  change.timestamp_ns = lastTimestampNs();
  change.armed = read(def.arm.state) != 0.0;
  if (def.arm.checks >= 0) {
    change.checks = static_cast<uint32_t>(read(def.arm.checks));
  }
  if (def.arm.forced >= 0) {
    change.forced = read(def.arm.forced) != 0.0;
  }
  if (def.arm.method >= 0) {
    change.method = static_cast<int>(read(def.arm.method));
  }
  arm_changes_.push_back(change);
}

void Parser::bufferMode(
    const uint8_t* payload, const MessageDef& def, size_t group, const SampleValue* values, size_t count) {
  if (def.mode_idx < 0) {
    return;
  }
  const int mode = payload[def.fields[static_cast<size_t>(def.mode_idx)].offset];
  int reason = -1;
  if (def.mode_reason_idx >= 0) {
    const FieldDef& field = def.fields[static_cast<size_t>(def.mode_reason_idx)];
    reason = static_cast<int>(decodeDouble(payload + field.offset, field.fmt_char));
  }
  deferred_modes_.add(group, lastTimestampNs(), mode, reason, values, count);
}

void Parser::collectVehicleEvidence(const uint8_t* payload, const MessageDef& def) {
  for (const auto& field : def.fields) {
    if (field.label == "BU" && (field.fmt_char == 'B' || field.fmt_char == 'M')) {
      vehicle_detector_.setBuildId(payload[field.offset]);
    } else if (field.label == "FWS" && field.is_string) {
      vehicle_detector_.setVerFirmware(readCString(payload + field.offset, field.byte_size));
    }
  }
}

void Parser::parseUnitPacket(const uint8_t* payload, const MessageDef& def) {
  char type_id = 0;
  std::string unit_str;

  for (const auto& field : def.fields) {
    if (field.label == "Id" && (field.fmt_char == 'b' || field.fmt_char == 'B')) {
      type_id = static_cast<char>(readLe<int8_t>(payload + field.offset));
    } else if (field.label == "Label" && field.is_string) {
      unit_str = readCString(payload + field.offset, field.byte_size);
    }
  }

  if (type_id != 0) {
    unit_table_[type_id] = unit_str;
  }
}

void Parser::parseMultPacket(const uint8_t* payload, const MessageDef& def) {
  char type_id = 0;
  double mult_val = 1.0;

  for (const auto& field : def.fields) {
    if (field.label == "Id" && (field.fmt_char == 'b' || field.fmt_char == 'B')) {
      type_id = static_cast<char>(readLe<int8_t>(payload + field.offset));
    } else if (field.label == "Mult" && field.fmt_char == 'd') {
      mult_val = readLe<double>(payload + field.offset);
    }
  }

  if (type_id != 0) {
    mult_table_[type_id] = mult_val;
  }
}

void Parser::parseFmtuPacket(const uint8_t* payload, const MessageDef& def) {
  uint8_t fmt_type = 0;
  char units[16] = {};
  char mults[16] = {};

  for (const auto& field : def.fields) {
    if (field.label == "FmtType") {
      if (field.fmt_char == 'B' || field.fmt_char == 'b') {
        fmt_type = payload[field.offset];
      } else if (field.fmt_char == 'H') {
        fmt_type = static_cast<uint8_t>(readLe<uint16_t>(payload + field.offset));
      }
    } else if (field.label == "UnitIds" && field.is_string) {
      std::memcpy(units, payload + field.offset, std::min(field.byte_size, size_t{16}));
    } else if (field.label == "MultIds" && field.is_string) {
      std::memcpy(mults, payload + field.offset, std::min(field.byte_size, size_t{16}));
    }
  }

  if (fmt_valid_[fmt_type]) {
    applyFmtu(fmt_table_[fmt_type], units, mults);
  } else {
    std::memcpy(pending_fmtu_[fmt_type].units, units, 16);
    std::memcpy(pending_fmtu_[fmt_type].multipliers, mults, 16);
    pending_fmtu_valid_[fmt_type] = true;
  }
}

void Parser::applyFmtu(MessageDef& def, const char* units16, const char* mults16) {
  const size_t n = std::min(def.fields.size(), size_t{16});
  for (size_t i = 0; i < n; i++) {
    if (units16[i] != '\0') {
      def.fields[i].unit_id = units16[i];
    }
    if (mults16[i] != '\0') {
      def.fields[i].mult_id = mults16[i];
    }
  }
}

void Parser::applyPendingFmtu(uint8_t msg_type) {
  if (!pending_fmtu_valid_[msg_type]) {
    return;
  }

  applyFmtu(fmt_table_[msg_type], pending_fmtu_[msg_type].units, pending_fmtu_[msg_type].multipliers);
  pending_fmtu_valid_[msg_type] = false;
}

void Parser::parseFilePacket(const uint8_t* payload, const MessageDef& def) {
  std::string filename;
  uint32_t offset = 0;
  uint8_t length = 0;
  const uint8_t* data_ptr = nullptr;
  size_t data_size = 0;

  for (const auto& field : def.fields) {
    if (field.label == "FileName" && field.is_string) {
      filename = readCString(payload + field.offset, field.byte_size);
    } else if (field.label == "Offset" && field.fmt_char == 'I') {
      offset = readLe<uint32_t>(payload + field.offset);
    } else if (field.label == "Length" && field.fmt_char == 'B') {
      length = payload[field.offset];
    } else if (field.label == "Data") {
      data_ptr = payload + field.offset;
      data_size = field.byte_size;
    }
  }

  if (filename.empty() || data_ptr == nullptr || length == 0) {
    return;
  }
  const size_t chunk_len = std::min({static_cast<size_t>(length), size_t{64}, data_size});
  if (chunk_len == 0) {
    return;
  }

  FileChunk chunk;
  chunk.offset = offset;
  chunk.declared_length = length;
  chunk.length = static_cast<uint8_t>(chunk_len);
  chunk.log_pos = static_cast<size_t>(data_ptr - data_);
  file_chunks_[filename].push_back(chunk);
}

namespace {

constexpr int64_t kGpsEpochUnixSeconds = 315964800;  // 1980-01-06T00:00:00Z

// Days from 1970-01-01 to a civil date (Howard Hinnant's days_from_civil).
constexpr int64_t daysFromCivil(int64_t y, int64_t m, int64_t d) {
  y -= m <= 2 ? 1 : 0;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const int64_t yoe = y - era * 400;
  const int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

constexpr int64_t unixAt(int64_t y, int64_t m, int64_t d) {
  return daysFromCivil(y, m, d) * 86400;
}

// IERS leap seconds: from this UTC day on, GPS time is `gps_minus_utc` seconds ahead of UTC.
struct LeapSecond {
  int64_t utc_unix;
  int gps_minus_utc;
};
constexpr LeapSecond kLeapSeconds[] = {
    {unixAt(1981, 7, 1), 1},  {unixAt(1982, 7, 1), 2},  {unixAt(1983, 7, 1), 3},  {unixAt(1985, 7, 1), 4},
    {unixAt(1988, 1, 1), 5},  {unixAt(1990, 1, 1), 6},  {unixAt(1991, 1, 1), 7},  {unixAt(1992, 7, 1), 8},
    {unixAt(1993, 7, 1), 9},  {unixAt(1994, 7, 1), 10}, {unixAt(1996, 1, 1), 11}, {unixAt(1997, 7, 1), 12},
    {unixAt(1999, 1, 1), 13}, {unixAt(2006, 1, 1), 14}, {unixAt(2009, 1, 1), 15}, {unixAt(2012, 7, 1), 16},
    {unixAt(2015, 7, 1), 17}, {unixAt(2017, 1, 1), 18},
};

}  // namespace

int leapSecondsAtGps(int64_t gps_seconds) {
  int result = 0;
  for (const LeapSecond& leap : kLeapSeconds) {
    // At the start of the day the new offset takes effect, GPS time reads UTC + the new offset.
    if (gps_seconds + kGpsEpochUnixSeconds >= leap.utc_unix + leap.gps_minus_utc) {
      result = leap.gps_minus_utc;
    }
  }
  return result;
}

int64_t gpsToUnixNs(uint16_t week, uint32_t ms_of_week) {
  constexpr int64_t kSecondsPerWeek = 604800;
  const int64_t gps_seconds = int64_t{week} * kSecondsPerWeek + int64_t{ms_of_week} / 1000;
  const int64_t unix_seconds = kGpsEpochUnixSeconds + gps_seconds - leapSecondsAtGps(gps_seconds);
  return unix_seconds * 1'000'000'000 + int64_t{ms_of_week % 1000} * 1'000'000;
}

std::optional<int64_t> Parser::findGpsOffsetNs(const uint8_t* data, size_t length) {
  constexpr uint8_t kGpsFixed3D = 3;  // GPS_OK_FIX_3D
  constexpr uint32_t kMsPerWeek = 604800000;

  std::array<MessageDef, 256> defs;
  bool valid[256] = {};
  size_t pos = 0;
  while (pos + 3 <= length) {
    if (data[pos] != kHeadByte1 || data[pos + 1] != kHeadByte2) {
      pos++;
      continue;
    }
    const uint8_t msgid = data[pos + 2];
    pos += 3;

    if (msgid == kFmtMsgId) {
      if (pos + kFmtPayloadLen > length) {
        break;
      }
      MessageDef def = buildMessageDef(data + pos);
      pos += kFmtPayloadLen;
      const uint8_t type = def.msg_type;
      defs[type] = std::move(def);
      valid[type] = true;
      continue;
    }

    if (!valid[msgid] || defs[msgid].msg_len < 3) {
      pos -= 2;
      continue;
    }
    const MessageDef& def = defs[msgid];
    const size_t payload_len = static_cast<size_t>(def.msg_len) - 3;
    if (pos + payload_len > length) {
      pos -= 2;
      continue;
    }
    const uint8_t* payload = data + pos;
    pos += payload_len;

    if (def.name != "GPS" || def.payload_size > payload_len) {
      continue;
    }
    const auto field = [&](std::string_view label, char fmt_char) -> const uint8_t* {
      for (const FieldDef& f : def.fields) {
        if (f.label == label && f.fmt_char == fmt_char) {
          return payload + f.offset;
        }
      }
      return nullptr;
    };
    const uint8_t* time_us = field("TimeUS", 'Q');
    const uint8_t* status = field("Status", 'B') != nullptr ? field("Status", 'B') : field("Status", 'M');
    const uint8_t* ms = field("GMS", 'I');
    const uint8_t* week = field("GWk", 'H');
    if (time_us == nullptr || status == nullptr || ms == nullptr || week == nullptr) {
      continue;
    }

    const auto row_week = readLe<uint16_t>(week);
    const auto row_ms = readLe<uint32_t>(ms);
    if (*status < kGpsFixed3D || row_week == 0 || row_ms >= kMsPerWeek) {
      continue;
    }
    const int64_t offset = gpsToUnixNs(row_week, row_ms) - static_cast<int64_t>(readLe<uint64_t>(time_us) * 1000U);
    if (offset > 0) {
      return offset;
    }
  }
  return std::nullopt;
}

std::string sanitizeFileName(std::string_view raw) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(raw.size());
  for (const char ch : raw) {
    const auto u = static_cast<unsigned char>(ch);
    if (u >= 0x20 && u <= 0x7E && u != '%') {
      out += ch;
    } else {
      out += '%';
      out += kHex[u >> 4];
      out += kHex[u & 0x0F];
    }
  }
  return out;
}

std::vector<FileSegment> layoutEmbeddedFile(EmbeddedFile& file) {
  // Offsets and sizes are 64-bit so offset + length cannot wrap on 32-bit targets.
  struct Run {
    uint64_t end;
    size_t log_pos;  // log position of the byte at the run's start
  };
  // Disjoint runs keyed by start offset. Chunks are applied in log order, so a later chunk replaces what an
  // earlier one provided for the same bytes.
  std::map<uint64_t, Run> runs;
  file.overlap_bytes = 0;
  file.estimated_size = 0;

  for (const FileChunk& c : file.chunks) {
    const uint64_t start = c.offset;
    const uint64_t end = start + c.length;
    file.estimated_size = std::max<uint64_t>(file.estimated_size, start + c.declared_length);

    auto it = runs.lower_bound(start);
    if (it != runs.begin()) {
      auto prev = std::prev(it);
      if (prev->second.end > start) {
        it = prev;
      }
    }
    while (it != runs.end() && it->first < end) {
      const uint64_t run_start = it->first;
      const Run run = it->second;
      it = runs.erase(it);
      file.overlap_bytes += std::min(run.end, end) - std::max(run_start, start);
      if (run_start < start) {
        runs.emplace(run_start, Run{start, run.log_pos});
      }
      if (run.end > end) {
        it = runs.emplace(end, Run{run.end, run.log_pos + static_cast<size_t>(end - run_start)}).first;
        ++it;
      }
    }
    runs[start] = Run{end, c.log_pos};
  }

  std::vector<FileSegment> segments;
  uint64_t cursor = 0;
  file.covered_bytes = 0;
  file.gap_bytes = 0;
  for (const auto& [start, run] : runs) {
    if (start > cursor) {
      segments.push_back({cursor, start - cursor, 0, true});
      file.gap_bytes += start - cursor;
    }
    segments.push_back({start, run.end - start, run.log_pos, false});
    file.covered_bytes += run.end - start;
    cursor = run.end;
  }
  file.size = cursor;
  return segments;
}

bool streamEmbeddedFile(
    const EmbeddedFile& file, const uint8_t* log, size_t log_length,
    const std::function<bool(const uint8_t*, size_t)>& write) {
  EmbeddedFile layout_copy = file;
  for (const FileSegment& seg : layoutEmbeddedFile(layout_copy)) {
    // A gap is never filled in: the output would contain bytes the log does not have.
    if (seg.is_gap || seg.log_pos > log_length || seg.length > log_length - seg.log_pos ||
        !write(log + seg.log_pos, static_cast<size_t>(seg.length))) {
      return false;
    }
  }
  return true;
}

std::string embeddedFileDigest(const EmbeddedFile& file, const uint8_t* log, size_t log_length) {
  util::Sha256 hasher;
  const auto put_u64 = [&hasher](uint64_t v) {
    uint8_t bytes[8];
    for (size_t i = 0; i < 8; i++) {
      bytes[i] = static_cast<uint8_t>(v >> (8 * i));
    }
    hasher.update(bytes, sizeof(bytes));
  };

  put_u64(file.raw_name.size());
  hasher.update(reinterpret_cast<const uint8_t*>(file.raw_name.data()), file.raw_name.size());
  put_u64(file.chunks.size());
  for (const FileChunk& c : file.chunks) {
    if (c.log_pos > log_length || c.length > log_length - c.log_pos) {
      return {};
    }
    const uint8_t fixed[6] = {
        static_cast<uint8_t>(c.offset),
        static_cast<uint8_t>(c.offset >> 8),
        static_cast<uint8_t>(c.offset >> 16),
        static_cast<uint8_t>(c.offset >> 24),
        c.declared_length,
        c.length};
    hasher.update(fixed, sizeof(fixed));
    hasher.update(log + c.log_pos, c.length);
  }
  return hasher.hexDigest();
}

void Parser::indexEmbeddedFiles() {
  for (auto& [name, chunks] : file_chunks_) {
    EmbeddedFile ef;
    ef.raw_name = name;
    ef.name = sanitizeFileName(name);
    ef.chunks = std::move(chunks);
    layoutEmbeddedFile(ef);
    if (ef.size > kMaxEmbeddedFileSize) {
      continue;
    }

    ef.sha256 = embeddedFileDigest(ef, data_, length_);
    if (ef.sha256.empty()) {
      continue;
    }
    embedded_files_.push_back(std::move(ef));
  }
  file_chunks_.clear();
  std::sort(embedded_files_.begin(), embedded_files_.end(), [](const EmbeddedFile& a, const EmbeddedFile& b) {
    return a.name < b.name;
  });
}

}  // namespace pj_drone::ardupilot
