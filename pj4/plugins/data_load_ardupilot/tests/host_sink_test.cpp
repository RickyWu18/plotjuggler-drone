// SPDX-License-Identifier: MIT

#include "../host_sink.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <cstring>
#include <map>
#include <nlohmann/json.hpp>

namespace {

namespace ap = pj_drone::ardupilot;
using ap::LogMetadata;
using ardupilot_detail::HostSink;

/// A host that remembers what the sink registered and which metadata documents it received.
struct FakeHost {
  std::map<std::string, uint32_t> topics;             // topic name -> id
  std::map<uint32_t, std::string> topic_names;        // id -> topic name
  std::map<std::string, PJ_field_handle_t> fields;    // "topic/field" -> handle
  std::map<std::string, std::string> topic_metadata;  // topic name -> document
  std::map<std::string, std::string> field_metadata;  // "topic/field" -> document
  int refuse_after = -1;                              // refuse metadata calls once this many succeeded; -1 = never
  int accepted = 0;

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
  *out = it->second;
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
  for (const auto& [key, handle] : h.fields) {
    if (handle.id == field.id) {
      h.field_metadata[key] = std::string(json.data, json.size);
    }
  }
  return true;
}

class HostSinkDescribeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    vtable_.abi_version = PJ_ABI_VERSION;
    vtable_.struct_size = sizeof(vtable_);
    vtable_.ensure_topic = ensureTopic;
    vtable_.ensure_field = ensureField;
    vtable_.set_topic_metadata = setTopicMetadata;
    vtable_.set_field_metadata = setFieldMetadata;
    view_ = PJ::sdk::SourceWriteHostView(PJ_source_write_host_t{&fake_, &vtable_});
  }

  static std::string description(const std::string& document) {
    return nlohmann::json::parse(document).at("description").get<std::string>();
  }

  static LogMetadata metadata() {
    LogMetadata data;
    data.messages["ATT"].description = "Canonical attitude";
    data.messages["ATT"].fields = {
        {"Roll", {"achieved roll", "deg"}}, {"Pitch", {"", ""}}, {"Yaw", {"", "degheading"}}};
    data.messages["GPS"].description = "GPS data";
    data.messages["GPS"].fields = {{"Lat", {"latitude", "deg"}}};
    return data;
  }

  FakeHost fake_;
  PJ_source_write_host_vtable_t vtable_{};
  PJ::sdk::SourceWriteHostView view_;
};

TEST_F(HostSinkDescribeTest, DescribesTopicsAndFields) {
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, "deg"}, {"Pitch", ap::ValueType::kFloat32, ""}});
  sink.declareGroup("BARO", {{"Alt", ap::ValueType::kFloat32, "m"}});

  EXPECT_EQ(sink.describe(metadata()), "");

  EXPECT_EQ(description(fake_.topic_metadata.at("ATT")), "Canonical attitude");
  EXPECT_EQ(description(fake_.field_metadata.at("ATT/Roll")), "achieved roll");
  EXPECT_EQ(fake_.field_metadata.count("ATT/Pitch"), 0U) << "no description and no unit: nothing is sent";
  EXPECT_EQ(fake_.topic_metadata.count("BARO"), 0U) << "a message the metadata does not know is left alone";
  EXPECT_EQ(fake_.field_metadata.count("BARO/Alt"), 0U);
}

TEST_F(HostSinkDescribeTest, UnitIsTheLogsAndFallsBackToTheMetadatas) {
  HostSink sink(view_);
  sink.declareGroup(
      "ATT", {{"Roll", ap::ValueType::kFloat32, "rad"},
              {"Pitch", ap::ValueType::kFloat32, "rad"},
              {"Yaw", ap::ValueType::kFloat32, ""}});

  EXPECT_EQ(sink.describe(metadata()), "");

  const auto roll = nlohmann::json::parse(fake_.field_metadata.at("ATT/Roll"));
  EXPECT_EQ(roll.at("unit"), "rad") << "the log's unit wins over the metadata's \"deg\"";
  EXPECT_EQ(roll.at("description"), "achieved roll");
  const auto pitch = nlohmann::json::parse(fake_.field_metadata.at("ATT/Pitch"));
  EXPECT_EQ(pitch.at("unit"), "rad") << "no description, but the unit alone is still sent";
  EXPECT_FALSE(pitch.contains("description"));
  const auto yaw = nlohmann::json::parse(fake_.field_metadata.at("ATT/Yaw"));
  EXPECT_EQ(yaw.at("unit"), "degheading") << "the log gives none, so the metadata's is used";
}

TEST_F(HostSinkDescribeTest, InstanceTopicsFindTheirDescription) {
  HostSink sink(view_);
  sink.declareGroup("GPS/0", {{"Lat", ap::ValueType::kFloat64, "deg"}});

  EXPECT_EQ(sink.describe(metadata()), "");

  EXPECT_EQ(description(fake_.topic_metadata.at("GPS/0")), "GPS data");
  EXPECT_EQ(description(fake_.field_metadata.at("GPS/0/Lat")), "latitude");
}

TEST_F(HostSinkDescribeTest, SeriesNamesDoNotCarryTheUnit) {
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, "deg"}});

  EXPECT_EQ(fake_.fields.count("ATT/Roll"), 1U);
  EXPECT_EQ(fake_.fields.size(), 1U);
}

TEST_F(HostSinkDescribeTest, LongDescriptionIsClippedOnACharacterBoundary) {
  LogMetadata data;
  std::string text;
  for (int i = 0; i < 1500; ++i) {
    text += "\xE6\xBC\xA2";  // a 3-byte UTF-8 character
  }
  data.messages["ATT"].description = text;
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}});

  EXPECT_EQ(sink.describe(data), "");

  const std::string sent = description(fake_.topic_metadata.at("ATT"));  // parsing proves it is valid UTF-8
  EXPECT_LE(sent.size(), 2000U);
  EXPECT_GT(sent.size(), 1900U);
  EXPECT_EQ(sent.size() % 3, 0U);
}

TEST_F(HostSinkDescribeTest, StopsAtTheFirstRefusalAndSaysWhy) {
  fake_.refuse_after = 1;
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}});

  EXPECT_EQ(sink.describe(metadata()), "document too large");

  EXPECT_EQ(fake_.topic_metadata.count("ATT"), 1U);
  EXPECT_EQ(fake_.field_metadata.size(), 0U);
}

TEST_F(HostSinkDescribeTest, HostWithoutMetadataSlotsIsNotAnError) {
  vtable_.struct_size = offsetof(PJ_source_write_host_vtable_t, set_field_metadata);  // a 1.1 host
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}});

  EXPECT_EQ(sink.describe(metadata()), "");

  EXPECT_TRUE(fake_.topic_metadata.empty());
  EXPECT_TRUE(fake_.field_metadata.empty());
}

}  // namespace
