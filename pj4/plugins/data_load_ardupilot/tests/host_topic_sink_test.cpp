// SPDX-License-Identifier: MIT

#include "../host_topic_sink.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdio>
#include <cstring>
#include <map>
#include <nlohmann/json.hpp>

#include "pj_drone_core/ardupilot_new/decode.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"

namespace {

namespace ap = pj_drone::ardupilot_new;
using ardupilot_detail::HostTopicSink;

/// One value the sink appended: a number or a string.
struct Appended {
  PJ_primitive_type_t type;
  double number = 0.0;
  std::string text;
};

/// A host that remembers what the sink registered, which metadata documents it received and what rows it was given.
struct FakeHost {
  std::map<std::string, uint32_t> topics;                                 // topic name -> id
  std::map<uint32_t, std::string> topic_names;                            // id -> topic name
  std::map<std::string, PJ_field_handle_t> fields;                        // "topic/field" -> handle
  std::map<std::string, std::string> topic_metadata;                      // topic name -> document
  std::map<std::string, std::string> field_metadata;                      // "topic/field" -> document
  std::map<uint32_t, std::string> field_names;                            // field id -> "topic/field"
  std::vector<std::pair<int64_t, std::map<std::string, Appended>>> rows;  // timestamp, "topic/field" -> value
  int refuse_after = -1;  // refuse metadata calls once this many succeeded; -1 = never
  int accepted = 0;
  bool refuse_rows = false;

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

bool appendBoundRecord(
    void* ctx, PJ_topic_handle_t, int64_t timestamp, const PJ_bound_field_value_t* values, uint64_t count,
    PJ_error_t* error) noexcept {
  FakeHost& h = host(ctx);
  if (h.refuse_rows) {
    setError(error, "disk full");
    return false;
  }
  std::map<std::string, Appended> row;
  for (uint64_t i = 0; i < count; i++) {
    Appended value{values[i].value.type};
    switch (values[i].value.type) {
      case PJ_PRIMITIVE_TYPE_STRING:
        value.text.assign(values[i].value.data.as_string.data, values[i].value.data.as_string.size);
        break;
      case PJ_PRIMITIVE_TYPE_FLOAT64:
        value.number = values[i].value.data.as_float64;
        break;
      case PJ_PRIMITIVE_TYPE_FLOAT32:
        value.number = static_cast<double>(values[i].value.data.as_float32);
        break;
      case PJ_PRIMITIVE_TYPE_UINT64:
        value.number = static_cast<double>(values[i].value.data.as_uint64);
        break;
      case PJ_PRIMITIVE_TYPE_UINT8:
        value.number = values[i].value.data.as_uint8;
        break;
      default:
        break;
    }
    row[h.field_names[values[i].field.id]] = value;
  }
  h.rows.emplace_back(timestamp, std::move(row));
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

class HostTopicSinkTest : public ::testing::Test {
 protected:
  void SetUp() override {
    vtable_.abi_version = PJ_ABI_VERSION;
    vtable_.struct_size = sizeof(vtable_);
    vtable_.ensure_topic = ensureTopic;
    vtable_.ensure_field = ensureField;
    vtable_.append_bound_record = appendBoundRecord;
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

  EXPECT_EQ(fake_.rows.at(0).second.at("MODE/ModeName").text, "AUTO");
}

TEST_F(HostTopicSinkTest, TheHostRefusingARowStopsTheDecode) {
  HostTopicSink sink(view_);
  const size_t att = sink.declareTopic(attTopic());
  const std::vector<ap::SampleValue> values = {1.f, 2.f};
  fake_.refuse_rows = true;

  EXPECT_FALSE(sink.append(att, 1, values.data(), values.size()));
  EXPECT_EQ(sink.error(), "disk full");
  EXPECT_FALSE(sink.append(att, 2, values.data(), values.size())) << "after a refusal nothing more is sent";
}

TEST_F(HostTopicSinkTest, AMismatchedColumnCountIsAnInternalError) {
  HostTopicSink sink(view_);
  const size_t att = sink.declareTopic(attTopic());
  const std::vector<ap::SampleValue> values = {1.f};

  EXPECT_FALSE(sink.append(att, 1, values.data(), values.size()));
  EXPECT_NE(sink.error().find("mismatch"), std::string::npos);
}

}  // namespace
