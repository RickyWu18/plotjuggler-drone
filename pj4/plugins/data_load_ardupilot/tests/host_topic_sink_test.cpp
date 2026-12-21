// SPDX-License-Identifier: MIT

#include "../host_topic_sink.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdio>
#include <cstring>
#include <map>
#include <nlohmann/json.hpp>

#include "pj_drone_core/ardupilot/decode.hpp"
#include "pj_drone_core/ardupilot/prescan.hpp"

namespace {

namespace ap = pj_drone::ardupilot;
using ardupilot_detail::ArrowBatch;
using ardupilot_detail::HostTopicSink;

struct Appended {
  double number = 0.0;
  std::string text;
};

// Field maps are keyed by "topic/field".
struct FakeHost {
  std::map<std::string, uint32_t> topics;
  std::map<uint32_t, std::string> topic_names;
  std::map<std::string, PJ_field_handle_t> fields;
  std::map<std::string, std::string> topic_metadata;
  std::map<std::string, std::string> field_metadata;
  std::map<uint32_t, std::string> field_names;
  std::vector<std::pair<int64_t, std::map<std::string, Appended>>> rows;  // every stream's rows, in the order received
  int refuse_after = -1;                                                  // -1 = never
  int accepted = 0;
  bool refuse_stream = false;
  int streams = 0;
  std::string stream_timestamp_column;

  bool refuse() {
    return refuse_after >= 0 && accepted++ >= refuse_after;
  }
};

FakeHost& host(void* ctx) {
  return *static_cast<FakeHost*>(ctx);
}

void setError(PJ_error_t* error, const char* message) {
  std::memset(error, 0, sizeof(*error));
  error->code = PJ_ERROR_CODE_INTERNAL;
  std::snprintf(error->message, sizeof(error->message), "%s", message);
}

bool ensureTopic(void* ctx, PJ_string_view_t name, PJ_topic_handle_t* out, PJ_error_t*) noexcept {
  FakeHost& h = host(ctx);
  const std::string key(name.data, name.size);
  const auto id = static_cast<uint32_t>(h.topics.size() + 1);
  out->id = h.topics.emplace(key, id).first->second;
  h.topic_names[out->id] = key;
  return true;
}

bool ensureField(
    void* ctx, PJ_topic_handle_t topic, PJ_string_view_t name, PJ_primitive_type_t, PJ_field_handle_t* out,
    PJ_error_t*) noexcept {
  FakeHost& h = host(ctx);
  const std::string key = h.topic_names[topic.id] + "/" + std::string(name.data, name.size);
  const auto it = h.fields.emplace(key, PJ_field_handle_t{topic, static_cast<uint32_t>(h.fields.size() + 1)}).first;
  h.field_names[it->second.id] = key;
  *out = it->second;
  return true;
}

double numberAt(const ArrowArray* column, const char* format, int64_t row) {
  const void* data = column->buffers[1];
  switch (format[0]) {
    case 'c':
      return static_cast<const int8_t*>(data)[row];
    case 'C':
      return static_cast<const uint8_t*>(data)[row];
    case 's':
      return static_cast<const int16_t*>(data)[row];
    case 'S':
      return static_cast<const uint16_t*>(data)[row];
    case 'i':
      return static_cast<const int32_t*>(data)[row];
    case 'I':
      return static_cast<const uint32_t*>(data)[row];
    case 'l':
      return static_cast<double>(static_cast<const int64_t*>(data)[row]);
    case 'L':
      return static_cast<double>(static_cast<const uint64_t*>(data)[row]);
    case 'f':
      return static_cast<const float*>(data)[row];
    default:
      return static_cast<const double*>(data)[row];
  }
}

// Like a host: reads every batch into rows keyed "topic/column", first column as time, and releases the stream.
bool appendArrowStream(
    void* ctx, PJ_topic_handle_t topic, ArrowArrayStream* stream, PJ_string_view_t timestamp_column,
    PJ_error_t* error) noexcept {
  FakeHost& h = host(ctx);
  if (h.refuse_stream) {
    setError(error, "stream refused");
    return false;
  }
  ++h.streams;
  h.stream_timestamp_column.assign(timestamp_column.data, timestamp_column.size);
  PJ::sdk::ArrowSchemaHolder schema;
  if (stream->get_schema(stream, schema.out()) != 0) {
    setError(error, "unreadable schema");
    return false;
  }
  PJ::sdk::ArrowArrayHolder array;
  while (stream->get_next(stream, array.out()) == 0 && array.valid()) {
    const ArrowArray* root = array.get();
    for (int64_t row = 0; row < root->length; ++row) {
      std::map<std::string, Appended> values;
      for (int64_t c = 1; c < schema.get()->n_children; ++c) {
        const ArrowSchema* field = schema.get()->children[c];
        const ArrowArray* column = root->children[c];
        Appended value;
        if (field->format[0] == 'u') {
          const auto* offsets = static_cast<const int32_t*>(column->buffers[1]);
          value.text.assign(
              static_cast<const char*>(column->buffers[2]) + offsets[row],
              static_cast<size_t>(offsets[row + 1] - offsets[row]));
        } else {
          value.number = numberAt(column, field->format, row);
        }
        values[h.topic_names[topic.id] + "/" + field->name] = value;
      }
      h.rows.emplace_back(static_cast<const int64_t*>(root->children[0]->buffers[1])[row], std::move(values));
    }
  }
  stream->release(stream);
  return true;
}

bool setTopicMetadata(void* ctx, PJ_topic_handle_t topic, PJ_string_view_t json, PJ_error_t* error) noexcept {
  FakeHost& h = host(ctx);
  if (h.refuse()) {
    setError(error, "document too large");
    return false;
  }
  h.topic_metadata[h.topic_names[topic.id]] = std::string(json.data, json.size);
  return true;
}

bool setFieldMetadata(void* ctx, PJ_field_handle_t field, PJ_string_view_t json, PJ_error_t* error) noexcept {
  FakeHost& h = host(ctx);
  if (h.refuse()) {
    setError(error, "document too large");
    return false;
  }
  h.field_metadata[h.field_names[field.id]] = std::string(json.data, json.size);
  return true;
}

ap::TopicDecl attTopic() {
  ap::TopicDecl topic;
  topic.name = "ATT";
  topic.description = "Canonical attitude";
  topic.fields = {
      {"Roll", ap::ValueType::kFloat32, "deg", "achieved roll"}, {"Pitch", ap::ValueType::kFloat32, "", ""}};
  return topic;
}

ap::TopicDecl doubleTopic(const char* name) {
  ap::TopicDecl topic;
  topic.name = name;
  topic.fields = {{"V", ap::ValueType::kFloat64, "", ""}};
  return topic;
}

std::vector<int64_t> timestamps(const FakeHost& host) {
  std::vector<int64_t> out;
  for (const auto& row : host.rows) {
    out.push_back(row.first);
  }
  return out;
}

class HostTopicSinkTest : public ::testing::Test {
 protected:
  void SetUp() override {
    vtable_.abi_version = PJ_ABI_VERSION;
    vtable_.struct_size = sizeof(vtable_);
    vtable_.ensure_topic = ensureTopic;
    vtable_.ensure_field = ensureField;
    vtable_.append_arrow_stream = appendArrowStream;
    vtable_.set_topic_metadata = setTopicMetadata;
    vtable_.set_field_metadata = setFieldMetadata;
    view_ = PJ::sdk::SourceWriteHostView(PJ_source_write_host_t{&fake_, &vtable_});
  }

  static nlohmann::json parsed(const std::string& document) {
    return nlohmann::json::parse(document);
  }

  FakeHost fake_;
  PJ_source_write_host_vtable_t vtable_{};
  PJ::sdk::SourceWriteHostView view_;
};

TEST_F(HostTopicSinkTest, DeclaringATopicSendsItsDocumentsAtOnce) {
  HostTopicSink sink(view_);
  sink.declareTopic(attTopic());

  EXPECT_EQ(sink.describeError(), "");
  EXPECT_EQ(parsed(fake_.topic_metadata.at("ATT")).at("description"), "Canonical attitude");
  const auto roll = parsed(fake_.field_metadata.at("ATT/Roll"));
  EXPECT_EQ(roll.at("description"), "achieved roll");
  EXPECT_EQ(roll.at("unit"), "deg");
  EXPECT_EQ(fake_.field_metadata.count("ATT/Pitch"), 0U) << "no description and no unit: nothing is sent";
}

TEST_F(HostTopicSinkTest, AUnitAloneIsSentWithoutADescription) {
  HostTopicSink sink(view_);
  ap::TopicDecl topic;
  topic.name = "ATT";
  topic.fields = {{"Yaw", ap::ValueType::kFloat32, "deg", ""}};
  sink.declareTopic(topic);

  EXPECT_EQ(fake_.topic_metadata.count("ATT"), 0U) << "no message description: no topic document";
  const auto yaw = parsed(fake_.field_metadata.at("ATT/Yaw"));
  EXPECT_EQ(yaw.at("unit"), "deg");
  EXPECT_FALSE(yaw.contains("description"));
}

TEST_F(HostTopicSinkTest, AFieldTheHostMergedIsDescribedByItsFirstColumn) {
  HostTopicSink sink(view_);
  ap::TopicDecl topic;
  topic.name = "XKF";
  topic.fields = {{"V", ap::ValueType::kFloat32, "", "first"}, {"V", ap::ValueType::kFloat32, "", "second"}};
  sink.declareTopic(topic);

  EXPECT_EQ(parsed(fake_.field_metadata.at("XKF/V")).at("description"), "first");
}

TEST_F(HostTopicSinkTest, LongDescriptionIsClippedOnACharacterBoundary) {
  std::string text;
  for (int i = 0; i < 1500; ++i) {
    text += "\xE6\xBC\xA2";  // a 3-byte UTF-8 character
  }
  HostTopicSink sink(view_);
  ap::TopicDecl topic;
  topic.name = "ATT";
  topic.description = text;
  topic.fields = {{"Roll", ap::ValueType::kFloat32, "", ""}};
  sink.declareTopic(topic);

  EXPECT_EQ(sink.describeError(), "");
  const std::string sent = parsed(fake_.topic_metadata.at("ATT")).at("description").get<std::string>();
  EXPECT_LE(sent.size(), 2000U);
  EXPECT_GT(sent.size(), 1900U);
  EXPECT_EQ(sent.size() % 3, 0U);
}

TEST_F(HostTopicSinkTest, StopsDescribingAtTheFirstRefusalAndSaysWhy) {
  fake_.refuse_after = 1;
  HostTopicSink sink(view_);
  sink.declareTopic(attTopic());
  ap::TopicDecl gps;
  gps.name = "GPS";
  gps.description = "GPS data";
  gps.fields = {{"Lat", ap::ValueType::kFloat64, "deg", "latitude"}};
  sink.declareTopic(gps);

  EXPECT_EQ(sink.describeError(), "document too large");
  EXPECT_EQ(fake_.topic_metadata.count("ATT"), 1U);
  EXPECT_EQ(fake_.topic_metadata.count("GPS"), 0U) << "nothing more is sent after a refusal";
  EXPECT_EQ(sink.error(), "") << "a refused description is not a data error";
}

TEST_F(HostTopicSinkTest, HostWithoutMetadataSlotsIsNotAnError) {
  vtable_.struct_size = offsetof(PJ_source_write_host_vtable_t, set_field_metadata);  // a 1.1 host
  HostTopicSink sink(view_);
  sink.declareTopic(attTopic());

  EXPECT_EQ(sink.describeError(), "");
  EXPECT_TRUE(fake_.topic_metadata.empty());
  EXPECT_TRUE(fake_.field_metadata.empty());
}

TEST_F(HostTopicSinkTest, RowsGoToTheirTopicByColumn) {
  HostTopicSink sink(view_);
  const size_t att = sink.declareTopic(attTopic());
  const std::vector<ap::SampleValue> values = {1.5f, 2.5f};

  EXPECT_TRUE(sink.append(att, 1234, values.data(), values.size()));
  EXPECT_TRUE(sink.finish());

  ASSERT_EQ(fake_.rows.size(), 1U);
  EXPECT_EQ(fake_.rows[0].first, 1234);
  EXPECT_DOUBLE_EQ(fake_.rows[0].second.at("ATT/Roll").number, 1.5);
  EXPECT_DOUBLE_EQ(fake_.rows[0].second.at("ATT/Pitch").number, 2.5);
}

TEST_F(HostTopicSinkTest, AStringValueIsDelivered) {
  HostTopicSink sink(view_);
  ap::TopicDecl topic;
  topic.name = "MODE";
  topic.fields = {{"Mode", ap::ValueType::kUint8, "", ""}, {"ModeName", ap::ValueType::kString, "", ""}};
  const size_t mode = sink.declareTopic(topic);
  const std::vector<ap::SampleValue> values = {uint8_t{3}, std::string_view("AUTO")};

  EXPECT_TRUE(sink.append(mode, 1, values.data(), values.size()));
  EXPECT_TRUE(sink.finish());

  EXPECT_DOUBLE_EQ(fake_.rows.at(0).second.at("MODE/Mode").number, 3.0);
  EXPECT_EQ(fake_.rows.at(0).second.at("MODE/ModeName").text, "AUTO");
}

TEST_F(HostTopicSinkTest, AFieldTheHostMergedTakesItsFirstColumn) {
  HostTopicSink sink(view_);
  ap::TopicDecl topic;
  topic.name = "XKF";
  topic.fields = {{"V", ap::ValueType::kFloat32, "", ""}, {"V", ap::ValueType::kFloat32, "", ""}};
  const size_t xkf = sink.declareTopic(topic);
  const std::vector<ap::SampleValue> values = {1.f, 2.f};

  EXPECT_TRUE(sink.append(xkf, 1, values.data(), values.size()));
  EXPECT_TRUE(sink.finish());

  ASSERT_EQ(fake_.rows.size(), 1U);
  EXPECT_EQ(fake_.rows[0].second.size(), 1U) << "one column for the merged field";
  EXPECT_DOUBLE_EQ(fake_.rows[0].second.at("XKF/V").number, 1.0);
}

TEST_F(HostTopicSinkTest, AMismatchedColumnCountIsAnInternalError) {
  HostTopicSink sink(view_);
  const size_t att = sink.declareTopic(attTopic());
  const std::vector<ap::SampleValue> values = {1.f};

  EXPECT_FALSE(sink.append(att, 1, values.data(), values.size()));
  EXPECT_NE(sink.error().find("mismatch"), std::string::npos);
}

TEST_F(HostTopicSinkTest, RowsAreBufferedUntilFinish) {
  HostTopicSink sink(view_);
  const size_t att = sink.declareTopic(attTopic());
  for (int64_t i = 0; i < 3; ++i) {
    const std::vector<ap::SampleValue> values = {static_cast<float>(i), 0.f};
    ASSERT_TRUE(sink.append(att, 100 + i, values.data(), values.size()));
  }
  EXPECT_EQ(fake_.streams, 0);
  EXPECT_TRUE(fake_.rows.empty());

  EXPECT_TRUE(sink.finish());
  EXPECT_EQ(fake_.streams, 1);
  EXPECT_EQ(fake_.stream_timestamp_column, ArrowBatch::kTimestampColumn);
  EXPECT_EQ(timestamps(fake_), (std::vector<int64_t>{100, 101, 102}));
}

TEST_F(HostTopicSinkTest, AFullBatchIsSentWithoutWaitingForFinish) {
  HostTopicSink sink(view_);
  const size_t topic = sink.declareTopic(doubleTopic("A"));
  const std::vector<ap::SampleValue> value = {1.0};

  for (size_t i = 0; i + 1 < HostTopicSink::kBatchRows; ++i) {
    ASSERT_TRUE(sink.append(topic, static_cast<int64_t>(i), value.data(), value.size()));
  }
  EXPECT_EQ(fake_.streams, 0);
  ASSERT_TRUE(sink.append(topic, static_cast<int64_t>(HostTopicSink::kBatchRows - 1), value.data(), value.size()));
  EXPECT_EQ(fake_.streams, 1);
  EXPECT_EQ(fake_.rows.size(), HostTopicSink::kBatchRows);

  ASSERT_TRUE(sink.append(topic, 99999, value.data(), value.size()));
  EXPECT_TRUE(sink.finish());
  EXPECT_EQ(fake_.streams, 2);
  EXPECT_EQ(fake_.rows.back().first, 99999);
}

TEST_F(HostTopicSinkTest, TopicsAreBatchedIndependentlyAndKeepTheirOrder) {
  HostTopicSink sink(view_);
  const size_t a = sink.declareTopic(doubleTopic("A"));
  const size_t b = sink.declareTopic(doubleTopic("B"));
  const std::vector<ap::SampleValue> one = {1.0};
  const std::vector<ap::SampleValue> two = {2.0};

  ASSERT_TRUE(sink.append(a, 10, one.data(), 1));
  ASSERT_TRUE(sink.append(b, 11, two.data(), 1));
  ASSERT_TRUE(sink.append(a, 12, one.data(), 1));
  EXPECT_TRUE(sink.finish());

  EXPECT_EQ(fake_.streams, 2) << "one batch per topic";
  ASSERT_EQ(timestamps(fake_), (std::vector<int64_t>{10, 12, 11}));
  EXPECT_DOUBLE_EQ(fake_.rows[1].second.at("A/V").number, 1.0);
  EXPECT_DOUBLE_EQ(fake_.rows[2].second.at("B/V").number, 2.0);
}

TEST_F(HostTopicSinkTest, FinishWithNothingBufferedSendsNothing) {
  HostTopicSink sink(view_);
  sink.declareTopic(attTopic());
  EXPECT_TRUE(sink.finish());
  EXPECT_EQ(fake_.streams, 0);
}

TEST_F(HostTopicSinkTest, TheHostRefusingABatchStopsTheDecode) {
  HostTopicSink sink(view_);
  const size_t topic = sink.declareTopic(doubleTopic("A"));
  const std::vector<ap::SampleValue> value = {1.0};
  fake_.refuse_stream = true;

  for (size_t i = 0; i + 1 < HostTopicSink::kBatchRows; ++i) {
    ASSERT_TRUE(sink.append(topic, static_cast<int64_t>(i), value.data(), value.size())) << "buffered, not sent yet";
  }
  EXPECT_FALSE(sink.append(topic, 0, value.data(), value.size()));
  EXPECT_EQ(sink.error(), "stream refused");
  EXPECT_FALSE(sink.append(topic, 1, value.data(), value.size())) << "after a refusal nothing more is sent";
  EXPECT_FALSE(sink.finish());
}

TEST_F(HostTopicSinkTest, ARefusalAtFinishIsReported) {
  HostTopicSink sink(view_);
  const size_t topic = sink.declareTopic(doubleTopic("A"));
  const std::vector<ap::SampleValue> value = {1.0};
  ASSERT_TRUE(sink.append(topic, 1, value.data(), value.size()));
  fake_.refuse_stream = true;

  EXPECT_FALSE(sink.finish());
  EXPECT_EQ(sink.error(), "stream refused");
}

}  // namespace
