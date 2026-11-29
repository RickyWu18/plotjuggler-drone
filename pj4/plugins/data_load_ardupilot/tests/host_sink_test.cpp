// SPDX-License-Identifier: MIT

#include "../host_sink.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdio>
#include <cstring>
#include <map>
#include <nlohmann/json.hpp>

namespace {

namespace ap = pj_drone::ardupilot;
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

  static nlohmann::json parsed(const std::string& document) {
    return nlohmann::json::parse(document);
  }

  // ATT with Roll and Pitch, as DeferredDescriptions hands it to the sink.
  static ap::GroupDescription attDescription() {
    return {"Canonical attitude", {{"achieved roll", "deg"}, {"", ""}}};
  }

  FakeHost fake_;
  PJ_source_write_host_vtable_t vtable_{};
  PJ::sdk::SourceWriteHostView view_;
};

TEST_F(HostSinkDescribeTest, SendsTopicAndFieldDocuments) {
  HostSink sink(view_);
  const size_t att =
      sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, "deg"}, {"Pitch", ap::ValueType::kFloat32, ""}});

  sink.describeGroup(att, attDescription());

  EXPECT_EQ(sink.describeError(), "");
  EXPECT_EQ(parsed(fake_.topic_metadata.at("ATT")).at("description"), "Canonical attitude");
  const auto roll = parsed(fake_.field_metadata.at("ATT/Roll"));
  EXPECT_EQ(roll.at("description"), "achieved roll");
  EXPECT_EQ(roll.at("unit"), "deg");
  EXPECT_EQ(fake_.field_metadata.count("ATT/Pitch"), 0U) << "no description and no unit: nothing is sent";
}

TEST_F(HostSinkDescribeTest, AUnitAloneIsSentWithoutADescription) {
  HostSink sink(view_);
  const size_t att = sink.declareGroup("ATT", {{"Yaw", ap::ValueType::kFloat32, "deg"}});

  sink.describeGroup(att, {"", {{"", "deg"}}});

  EXPECT_EQ(fake_.topic_metadata.count("ATT"), 0U) << "no message description: no topic document";
  const auto yaw = parsed(fake_.field_metadata.at("ATT/Yaw"));
  EXPECT_EQ(yaw.at("unit"), "deg");
  EXPECT_FALSE(yaw.contains("description"));
}

TEST_F(HostSinkDescribeTest, AFieldTheHostMergedIsDescribedByItsFirstColumn) {
  HostSink sink(view_);
  const size_t group =
      sink.declareGroup("XKF", {{"V", ap::ValueType::kFloat32, ""}, {"V", ap::ValueType::kFloat32, ""}});

  sink.describeGroup(group, {"", {{"first", ""}, {"second", ""}}});

  EXPECT_EQ(parsed(fake_.field_metadata.at("XKF/V")).at("description"), "first");
}

TEST_F(HostSinkDescribeTest, SeriesNamesDoNotCarryTheUnit) {
  HostSink sink(view_);
  sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, "deg"}});

  EXPECT_EQ(fake_.fields.count("ATT/Roll"), 1U);
  EXPECT_EQ(fake_.fields.size(), 1U);
}

TEST_F(HostSinkDescribeTest, LongDescriptionIsClippedOnACharacterBoundary) {
  std::string text;
  for (int i = 0; i < 1500; ++i) {
    text += "\xE6\xBC\xA2";  // a 3-byte UTF-8 character
  }
  HostSink sink(view_);
  const size_t att = sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}});

  sink.describeGroup(att, {text, {{"", ""}}});

  EXPECT_EQ(sink.describeError(), "");
  // Parsing proves it is valid UTF-8.
  const std::string sent = parsed(fake_.topic_metadata.at("ATT")).at("description").get<std::string>();
  EXPECT_LE(sent.size(), 2000U);
  EXPECT_GT(sent.size(), 1900U);
  EXPECT_EQ(sent.size() % 3, 0U);
}

TEST_F(HostSinkDescribeTest, StopsAtTheFirstRefusalAndSaysWhy) {
  fake_.refuse_after = 1;
  HostSink sink(view_);
  const size_t att =
      sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}, {"Pitch", ap::ValueType::kFloat32, ""}});
  const size_t gps = sink.declareGroup("GPS", {{"Lat", ap::ValueType::kFloat64, ""}});

  sink.describeGroup(att, attDescription());
  sink.describeGroup(gps, {"GPS data", {{"latitude", "deg"}}});

  EXPECT_EQ(sink.describeError(), "document too large");
  EXPECT_EQ(fake_.topic_metadata.count("ATT"), 1U);
  EXPECT_EQ(fake_.field_metadata.size(), 0U);
  EXPECT_EQ(fake_.topic_metadata.count("GPS"), 0U) << "nothing more is sent after a refusal";
}

TEST_F(HostSinkDescribeTest, HostWithoutMetadataSlotsIsNotAnError) {
  vtable_.struct_size = offsetof(PJ_source_write_host_vtable_t, set_field_metadata);  // a 1.1 host
  HostSink sink(view_);
  const size_t att = sink.declareGroup("ATT", {{"Roll", ap::ValueType::kFloat32, ""}});

  sink.describeGroup(att, {"Canonical attitude", {{"achieved roll", ""}}});

  EXPECT_EQ(sink.describeError(), "");
  EXPECT_TRUE(fake_.topic_metadata.empty());
  EXPECT_TRUE(fake_.field_metadata.empty());
}

}  // namespace
