// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/log_metadata.hpp"

#include <gtest/gtest.h>

#include "bin_builder.hpp"
#include "pj_drone_core/ardupilot/decode.hpp"
#include "pj_drone_core/ardupilot/prescan.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kVer = 13;
constexpr uint8_t kAtt = 15;

class TopicRecorder : public TopicSink {
 public:
  size_t declareTopic(const TopicDecl& topic) override {
    topics.push_back(topic);
    return topics.size() - 1;
  }
  bool append(size_t, int64_t, const SampleValue*, size_t) override {
    return true;
  }
  std::vector<TopicDecl> topics;
};

/// A log of `build_id` (VER.BU) with one ATT row.
bb::Bytes attLog(uint8_t build_id) {
  bb::Bytes log;
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kAtt, 3 + 8 + 2, "ATT", "Qc", "TimeUS,Roll");
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, "", 64);
  bb::header(log, kAtt);
  bb::put<uint64_t>(log, 2);
  bb::put<int16_t>(log, 0);
  return log;
}

/// The ATT topic the decode of `log` declares.
TopicDecl attTopic(const bb::Bytes& log, const DecodeOptions& options = {}) {
  const ByteSpan span{log.data(), log.size()};
  TopicRecorder sink;
  decode(span, prescan(span), options, sink);
  for (const TopicDecl& topic : sink.topics) {
    if (topic.name == "ATT") {
      return topic;
    }
  }
  ADD_FAILURE() << "no ATT topic";
  return {};
}

}  // namespace

TEST(LogMetadata, EveryVehicleWithUpstreamMetadataHasABuiltInTable) {
  for (const VehicleType vehicle :
       {VehicleType::kCopter, VehicleType::kPlane, VehicleType::kRover, VehicleType::kSub}) {
    const LogMetadata* metadata = builtinLogMetadata(vehicle);
    ASSERT_NE(metadata, nullptr) << vehicleName(vehicle);
    EXPECT_EQ(metadata->git_sha.size(), 40u) << vehicleName(vehicle);
    const auto att = metadata->messages.find("ATT");
    ASSERT_NE(att, metadata->messages.end()) << vehicleName(vehicle);
    EXPECT_FALSE(att->second.description.empty()) << vehicleName(vehicle);
    EXPECT_TRUE(att->second.fields.count("Roll")) << vehicleName(vehicle);
  }
}

TEST(LogMetadata, BuiltInFieldsCarryTheirUnit) {
  const LogMetadata* copter = builtinLogMetadata(VehicleType::kCopter);
  ASSERT_NE(copter, nullptr);
  const MessageMetadata& att = copter->messages.at("ATT");
  EXPECT_EQ(att.fields.at("Roll").unit, "deg");
  EXPECT_FALSE(att.fields.at("Roll").description.empty());
  EXPECT_EQ(att.fields.at("AEKF").unit, "");
}

TEST(LogMetadata, HeliSharesCopterAndTheOthersHaveNone) {
  EXPECT_EQ(builtinLogMetadata(VehicleType::kHeli), builtinLogMetadata(VehicleType::kCopter));
  EXPECT_NE(builtinLogMetadata(VehicleType::kPlane), builtinLogMetadata(VehicleType::kCopter));
  for (const VehicleType vehicle :
       {VehicleType::kUnknown, VehicleType::kTracker, VehicleType::kPeriph, VehicleType::kBlimp}) {
    EXPECT_EQ(builtinLogMetadata(vehicle), nullptr) << vehicleName(vehicle);
  }
}

TEST(LogMetadata, AUserTableReplacesTheBuiltInOneAsAWhole) {
  const LogMetadata user;
  EXPECT_EQ(chooseLogMetadata(&user, VehicleType::kCopter), &user);
  EXPECT_EQ(chooseLogMetadata(nullptr, VehicleType::kCopter), builtinLogMetadata(VehicleType::kCopter));
  EXPECT_EQ(chooseLogMetadata(nullptr, VehicleType::kBlimp), nullptr);
}

TEST(LogMetadata, WithoutAUserTableTheDecodeDescribesTopicsFromTheBuiltInOne) {
  const TopicDecl topic = attTopic(attLog(2));  // Copter
  ASSERT_EQ(topic.fields.size(), 2u);
  const MessageMetadata& att = builtinLogMetadata(VehicleType::kCopter)->messages.at("ATT");
  EXPECT_EQ(topic.description, att.description);
  EXPECT_EQ(topic.fields[1].description, att.fields.at("Roll").description);
}

TEST(LogMetadata, AVehicleWithoutABuiltInTableGetsNoDescriptions) {
  const TopicDecl topic = attTopic(attLog(12));  // Blimp
  ASSERT_EQ(topic.fields.size(), 2u);
  EXPECT_EQ(topic.description, "");
  EXPECT_EQ(topic.fields[1].description, "");
}

TEST(LogMetadata, AnEmptyUserTableSilencesTheBuiltInOne) {
  const LogMetadata user;
  DecodeOptions options;
  options.log_metadata = &user;
  EXPECT_EQ(attTopic(attLog(2), options).description, "");
}
