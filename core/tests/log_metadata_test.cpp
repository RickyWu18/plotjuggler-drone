// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/log_metadata.hpp"

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "bin_builder.hpp"
#include "pj_drone_core/ardupilot/parser.hpp"

namespace {

namespace ap = pj_drone::ardupilot;

TEST(LogMetadata, BuiltinTablesCarryTheirCommit) {
  for (ap::VehicleType vehicle :
       {ap::VehicleType::kCopter, ap::VehicleType::kPlane, ap::VehicleType::kRover, ap::VehicleType::kSub}) {
    const auto* metadata = ap::builtinLogMetadata(vehicle);
    ASSERT_NE(metadata, nullptr) << ap::vehicleName(vehicle);
    EXPECT_EQ(metadata->git_sha.size(), 40U) << ap::vehicleName(vehicle);
    ASSERT_TRUE(metadata->messages.count("ATT")) << ap::vehicleName(vehicle);
    EXPECT_FALSE(metadata->messages.at("ATT").description.empty());
    EXPECT_FALSE(metadata->messages.at("ATT").fields.empty());
  }
}

TEST(LogMetadata, BuiltinFieldsCarryTheirUnit) {
  const auto* copter = ap::builtinLogMetadata(ap::VehicleType::kCopter);
  ASSERT_NE(copter, nullptr);
  EXPECT_EQ(copter->messages.at("ATT").fields.at("Roll").unit, "deg");
  EXPECT_FALSE(copter->messages.at("ATT").fields.at("Roll").description.empty());
  EXPECT_EQ(copter->messages.at("ATT").fields.at("AEKF").unit, "");
}

TEST(LogMetadata, HeliUsesCopterAndOthersHaveNoTable) {
  EXPECT_EQ(ap::builtinLogMetadata(ap::VehicleType::kHeli), ap::builtinLogMetadata(ap::VehicleType::kCopter));
  for (ap::VehicleType vehicle :
       {ap::VehicleType::kUnknown, ap::VehicleType::kTracker, ap::VehicleType::kPeriph, ap::VehicleType::kBlimp}) {
    EXPECT_EQ(ap::builtinLogMetadata(vehicle), nullptr) << ap::vehicleName(vehicle);
  }
}

// Keeps what the parser declares and describes, by group name.
class DescribingSink : public ap::SampleSink {
 public:
  size_t declareGroup(const std::string& name, const std::vector<ap::FieldSpec>&) override {
    names.push_back(name);
    return names.size() - 1;
  }
  bool append(size_t, int64_t, const ap::SampleValue*, size_t) override {
    return true;
  }
  void describeGroup(size_t group, const ap::GroupDescription& description) override {
    described[names.at(group)] = description;
  }
  std::vector<std::string> names;
  std::map<std::string, ap::GroupDescription> described;
};

// ATT (130): "Qff" TimeUS,Roll,Pitch (3 + 8 + 4 + 4 = 19 bytes).
void attRecord(std::vector<uint8_t>& log) {
  bin_builder::header(log, 130);
  bin_builder::put<uint64_t>(log, 1000000);
  bin_builder::put<float>(log, 1.0F);
  bin_builder::put<float>(log, 2.0F);
}

std::vector<uint8_t> copterAttLog() {
  std::vector<uint8_t> log;
  bin_builder::fmt(log, 134, 76, "VER", "QBZ", "TimeUS,BU,FWS");
  bin_builder::fmt(log, 130, 19, "ATT", "Qff", "TimeUS,Roll,Pitch");
  attRecord(log);  // before the VER: the vehicle is only known later
  bin_builder::header(log, 134);
  bin_builder::put<uint64_t>(log, 500000);
  bin_builder::put<uint8_t>(log, 2);  // build id 2: Copter
  bin_builder::putStr(log, "ArduCopter V4.5.0", 64);
  return log;
}

TEST(LogMetadata, TheLogsVehicleChoosesTheBuiltinDescriptions) {
  const auto log = copterAttLog();
  DescribingSink sink;
  ap::Parser parser(log.data(), log.size(), {}, &sink);

  ASSERT_EQ(parser.vehicle().type, ap::VehicleType::kCopter);
  EXPECT_EQ(parser.logMetadata(), ap::builtinLogMetadata(ap::VehicleType::kCopter));
  ASSERT_TRUE(sink.described.count("ATT"));
  const ap::GroupDescription& att = sink.described.at("ATT");
  EXPECT_EQ(att.description, parser.logMetadata()->messages.at("ATT").description);
  ASSERT_EQ(att.fields.size(), 3U);
  EXPECT_FALSE(att.fields[1].description.empty());
  EXPECT_EQ(att.fields[1].unit, "deg") << "the log declares no unit for Roll, so the metadata's is used";
}

TEST(LogMetadata, NoVehicleMeansNoDescriptions) {
  std::vector<uint8_t> log;
  bin_builder::fmt(log, 130, 19, "ATT", "Qff", "TimeUS,Roll,Pitch");
  attRecord(log);
  DescribingSink sink;
  ap::Parser parser(log.data(), log.size(), {}, &sink);

  EXPECT_EQ(parser.logMetadata(), nullptr);
  EXPECT_TRUE(sink.described.empty());
}

TEST(LogMetadata, TheGivenMetadataReplacesTheBuiltinOneAsAWhole) {
  ap::LogMetadata user;
  user.messages["GPS"].description = "GPS data";
  user.messages["GPS"].fields["V"] = {"velocity", "m/s"};
  // GPS (150): "QBf" TimeUS,I,V (3 + 8 + 1 + 4 = 16 bytes), two instances.
  auto log = copterAttLog();
  bin_builder::fmt(log, 150, 16, "GPS", "QBf", "TimeUS,I,V");
  const uint8_t instances[] = {0, 1};
  for (const uint8_t instance : instances) {
    bin_builder::header(log, 150);
    bin_builder::put<uint64_t>(log, 10);
    bin_builder::put<uint8_t>(log, instance);
    bin_builder::put<float>(log, 1.0F);
  }
  ap::ParserOptions options;
  options.hash_instance = true;
  options.log_metadata = &user;
  DescribingSink sink;
  ap::Parser parser(log.data(), log.size(), options, &sink);

  EXPECT_EQ(parser.logMetadata(), &user);
  EXPECT_EQ(sink.described.count("ATT"), 0U) << "never mixed with the built-in descriptions";
  for (const char* name : {"GPS/#0", "GPS/#1"}) {
    ASSERT_TRUE(sink.described.count(name)) << name;
    const ap::GroupDescription& gps = sink.described.at(name);
    EXPECT_EQ(gps.description, "GPS data");
    ASSERT_EQ(gps.fields.size(), 3U);
    EXPECT_EQ(gps.fields[0].description, "") << "a field the metadata does not know";
    EXPECT_EQ(gps.fields[2].description, "velocity");
    EXPECT_EQ(gps.fields[2].unit, "m/s");
  }
}

TEST(LogMetadata, TheUnitTheLogDeclaresWins) {
  ap::LogMetadata user;
  user.messages["XYZ"].fields = {{"TimeUS", {"time", "s"}}, {"Val", {"value", "cm"}}, {"Raw", {"", ""}}};
  std::vector<uint8_t> log;
  // UNIT: "QbZ" TimeUS,Id,Label (76); FMTU: "QBNN" TimeUS,FmtType,UnitIds,MultIds (44); XYZ: "QHH" (15).
  bin_builder::fmt(log, 200, 76, "UNIT", "QbZ", "TimeUS,Id,Label");
  bin_builder::fmt(log, 201, 44, "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds");
  bin_builder::header(log, 200);
  bin_builder::put<uint64_t>(log, 0);
  bin_builder::put<int8_t>(log, 'm');
  bin_builder::putStr(log, "m", 64);
  bin_builder::fmt(log, 140, 15, "XYZ", "QHH", "TimeUS,Val,Raw");
  bin_builder::header(log, 201);
  bin_builder::put<uint64_t>(log, 0);
  bin_builder::put<uint8_t>(log, 140);
  bin_builder::putStr(log, "?mm", 16);
  bin_builder::putStr(log, "---", 16);
  bin_builder::header(log, 140);
  bin_builder::put<uint64_t>(log, 1);
  bin_builder::put<uint16_t>(log, 5);
  bin_builder::put<uint16_t>(log, 6);
  ap::ParserOptions options;
  options.log_metadata = &user;
  DescribingSink sink;
  ap::Parser parser(log.data(), log.size(), options, &sink);

  ASSERT_TRUE(sink.described.count("XYZ"));
  const auto& fields = sink.described.at("XYZ").fields;
  ASSERT_EQ(fields.size(), 3U);
  EXPECT_EQ(fields[0].unit, "s") << "the log gives TimeUS no unit";
  EXPECT_EQ(fields[1].unit, "m") << "the log's unit, not the metadata's \"cm\"";
  EXPECT_EQ(fields[1].description, "value");
  EXPECT_EQ(fields[2].unit, "m") << "the metadata gives none, the log does";
}

}  // namespace
