// The settings, the world record and the checks made before a trajectory is created, without a host.
#include <gtest/gtest.h>

#include <numbers>
#include <string>

#include "catalog.hpp"

namespace {

using namespace pj_drone::trajectory;

Settings cartesian(const std::string& dataset) {
  Settings s;
  s.pos_fields = {
      FieldRef{dataset, "local/x"},
      FieldRef{dataset, "local/y"},
      FieldRef{dataset, "local/z"},
  };
  s.name = "flight1";
  return s;
}

DatasetFields dataset(const std::string& name, PJ::DatasetId id) {
  DatasetFields d;
  d.name = name;
  d.id = id;
  for (const char* path : {"local/x", "local/y", "local/z", "alt/z", "att/yaw"}) {
    const std::string p(path);
    d.fields.push_back({p, p.substr(0, p.find('/')), {}});
  }
  return d;
}

TEST(Settings, PresetFactors) {
  EXPECT_DOUBLE_EQ(presetScale(LengthUnit::kFoot), 0.3048);
  EXPECT_DOUBLE_EQ(presetScale(LengthUnit::kMillimetre), 1e-3);
  EXPECT_DOUBLE_EQ(presetScale(AngleUnit::kDegree), std::numbers::pi / 180);
  EXPECT_DOUBLE_EQ(presetScale(GeoUnit::kDegE7), 1e-7);
  EXPECT_DOUBLE_EQ(presetScale(GeoUnit::kRadian), 180 / std::numbers::pi);
}

TEST(Settings, ConfigTakesTheCustomFactorTheUserTyped) {
  Settings s;
  s.length_unit = LengthUnit::kCustom;
  s.length_scale = "0.5";
  s.attitude_kind = AttitudeKind::kHeading;
  s.angle_unit = AngleUnit::kRadian;
  const auto c = configFrom(s);
  ASSERT_TRUE(c) << c.error();
  EXPECT_DOUBLE_EQ(c->metres_per_unit, 0.5);
  EXPECT_DOUBLE_EQ(c->radians_per_unit, 1.0);
}

TEST(Settings, ConfigRefusesABadFactorOnlyWhereItIsUsed) {
  Settings s;
  s.geo_unit = GeoUnit::kCustom;  // Cartesian input: not used
  s.geo_scale = "abc";
  EXPECT_TRUE(configFrom(s));
  s.position_kind = PositionKind::kWgs84;
  EXPECT_FALSE(configFrom(s));
  s.geo_scale = "0";
  EXPECT_FALSE(configFrom(s));
}

TEST(Settings, CustomOriginNeedsThreeNumbersInRange) {
  Settings s;
  s.position_kind = PositionKind::kWgs84;
  s.origin_mode = OriginMode::kCustom;
  s.origin = {"25.0", "121.5", ""};
  EXPECT_FALSE(configFrom(s));
  s.origin = {"95", "121.5", "10"};
  EXPECT_FALSE(configFrom(s));
  s.origin = {"25.0", "121.5", "10"};
  const auto c = configFrom(s);
  ASSERT_TRUE(c) << c.error();
  EXPECT_EQ(c->custom_origin, (Vec3{25.0, 121.5, 10.0}));
}

TEST(Settings, CartesianCustomOriginUsesTheAnchorUnitAndTheInputAxes) {
  Settings s;
  s.axes = WorldAxes::kEnu;
  s.length_unit = LengthUnit::kCentimetre;  // the input unit does not apply to the anchor
  s.origin_mode = OriginMode::kCustom;
  s.anchor_length_unit = LengthUnit::kMillimetre;
  s.origin = {"1000", "2000", "3000"};  // ENU
  const auto c = configFrom(s);
  ASSERT_TRUE(c) << c.error();
  // NED metres
  EXPECT_NEAR(c->custom_origin.x, 2.0, 1e-12);
  EXPECT_NEAR(c->custom_origin.y, 1.0, 1e-12);
  EXPECT_NEAR(c->custom_origin.z, -3.0, 1e-12);
}

TEST(Settings, Wgs84CustomOriginUsesTheAnchorUnits) {
  Settings s;
  s.position_kind = PositionKind::kWgs84;
  s.origin_mode = OriginMode::kCustom;
  s.anchor_geo_unit = GeoUnit::kDegE7;
  s.anchor_length_unit = LengthUnit::kCustom;
  s.anchor_length_scale = "0.5";
  s.origin = {"250000000", "1215000000", "20"};
  const auto c = configFrom(s);
  ASSERT_TRUE(c) << c.error();
  EXPECT_NEAR(c->custom_origin.x, 25.0, 1e-9);
  EXPECT_NEAR(c->custom_origin.y, 121.5, 1e-9);
  EXPECT_DOUBLE_EQ(c->custom_origin.z, 10.0);
  s.anchor_geo_unit = GeoUnit::kDegree;  // 2.5e8 degrees: out of range once converted
  EXPECT_FALSE(configFrom(s));
}

TEST(Settings, AnchorUnitFactorIsCheckedOnlyForACustomOrigin) {
  Settings s;
  s.anchor_length_unit = LengthUnit::kCustom;
  s.anchor_length_scale = "abc";
  EXPECT_TRUE(configFrom(s));
  s.origin_mode = OriginMode::kCustom;
  s.origin = {"1", "2", "3"};
  EXPECT_FALSE(configFrom(s));
}

TEST(Settings, ModelSizeIsCheckedOnlyWithAModel) {
  Settings s;
  s.model_size = "abc";
  EXPECT_TRUE(modelSize(s));
  s.vehicle_model = VehicleModel::kFixedWing;
  EXPECT_FALSE(modelSize(s));
  s.model_size = "0";
  EXPECT_FALSE(modelSize(s));
  s.model_size = "2.5";
  ASSERT_TRUE(modelSize(s));
  EXPECT_DOUBLE_EQ(*modelSize(s), 2.5);
}

TEST(Settings, SaveAndLoadRoundTrip) {
  Settings s = cartesian("flight");
  s.attitude_kind = AttitudeKind::kRpy;
  s.vehicle_axes = VehicleFrame::kFlu;
  s.time_style = TimeStyle::kClock;
  s.range_lower = 100;
  const auto loaded = loadSettings(saveSettings(s));
  ASSERT_TRUE(loaded);
  EXPECT_EQ(saveSettings(*loaded), saveSettings(s));
  EXPECT_EQ(loaded->attitude_kind, AttitudeKind::kRpy);
}

TEST(Settings, OutOfRangeChoiceFallsBackToTheFirst) {
  const auto loaded = loadSettings(R"({"attitude_kind": 9, "length_unit": -1})");
  ASSERT_TRUE(loaded);
  EXPECT_EQ(loaded->attitude_kind, AttitudeKind::kNone);
  EXPECT_EQ(loaded->length_unit, LengthUnit::kMillimetre);
}

TEST(WorldRecord, RoundTripsThroughTopicMetadata) {
  const TrajectoryRecord record{"flight1", "map", {true, {25.0330, 121.5654, 0.1}}};
  PJ::sdk::ObjectTopicMetadataBuilder metadata;
  writeRecord(record, metadata);
  const auto json = metadata.build();
  ASSERT_TRUE(json) << json.error();
  const auto read = readRecord(*json);
  ASSERT_TRUE(read);
  EXPECT_EQ(read->name, "flight1");
  EXPECT_EQ(read->world, "map");
  EXPECT_EQ(read->anchor, record.anchor);
}

TEST(WorldRecord, OtherTopicsHaveNone) {
  EXPECT_FALSE(readRecord(R"({"builtin_object_type": "kFrameTransforms"})"));
  EXPECT_FALSE(readRecord("not json"));
}

TEST(Request, NamesTheSeriesOfOneDataset) {
  const Catalog catalog{dataset("flight", 7)};
  Settings s = cartesian("flight");
  s.attitude_kind = AttitudeKind::kHeading;
  s.att_fields[0] = {"flight", "att/yaw"};
  const auto request = validateRequest(s, catalog);
  ASSERT_TRUE(request) << request.error();
  EXPECT_EQ(request->selection.dataset, 7u);
  EXPECT_EQ(request->selection.att, std::vector<std::string>{"att/yaw"});
  EXPECT_EQ(request->world, "world");
  EXPECT_FALSE(request->existing_anchor);
}

TEST(Request, RefusesSeriesFromTwoDatasets) {
  const Catalog catalog{dataset("flight", 1), dataset("other", 2)};
  Settings s = cartesian("flight");
  s.pos_fields[2].dataset = "other";
  EXPECT_FALSE(validateRequest(s, catalog));
}

TEST(Request, RefusesHorizontalComponentsFromTwoTopics) {
  const Catalog catalog{dataset("flight", 1)};
  Settings s = cartesian("flight");
  s.pos_fields[1].path = "alt/z";
  const auto request = validateRequest(s, catalog);
  ASSERT_FALSE(request);
  EXPECT_EQ(request.error(), "x and y must come from the same topic");
}

TEST(Request, ExistingWorldKeepsItsAnchorAndCoordinates) {
  Catalog catalog{dataset("flight", 1)};
  catalog[0].worlds["map"] = WorldAnchor{false, {1, 2, 3}};
  Settings s = cartesian("flight");
  s.world_select = "map";
  const auto request = validateRequest(s, catalog);
  ASSERT_TRUE(request) << request.error();
  EXPECT_EQ(request->world, "map");
  ASSERT_TRUE(request->existing_anchor);
  EXPECT_EQ(request->existing_anchor->point, (Vec3{1, 2, 3}));

  s.position_kind = PositionKind::kWgs84;
  EXPECT_FALSE(validateRequest(s, catalog));
}

TEST(Request, NewWorldMustNotReuseATakenName) {
  Catalog catalog{dataset("flight", 1)};
  catalog[0].worlds["map"] = WorldAnchor{};
  catalog[0].trajectories.insert("drone");
  Settings s = cartesian("flight");
  s.world_frame = "map";  // a world already: select it instead
  EXPECT_FALSE(validateRequest(s, catalog));
  s.world_frame = "drone";  // a trajectory's vehicle frame
  EXPECT_FALSE(validateRequest(s, catalog));
  s.world_frame = "world";
  s.name = "map";  // the vehicle frame must not be a world
  EXPECT_FALSE(validateRequest(s, catalog));
}

}  // namespace
