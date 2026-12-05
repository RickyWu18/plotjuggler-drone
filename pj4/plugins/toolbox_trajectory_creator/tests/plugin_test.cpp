// Loads the built plugin through the host loader: checks the exports, the config round trip and the dialog.
#include <gtest/gtest.h>

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <tuple>

#include "pj_base/sdk/service_traits.hpp"
#include "pj_plugins/host/dialog_handle.hpp"
#include "pj_plugins/host/service_registry_builder.hpp"
#include "pj_plugins/host/toolbox_library.hpp"
#include "pj_plugins/host/widget_event_builder.hpp"
#include "pj_plugins/testing/toolbox_test_store.hpp"

#ifndef PJ_TRAJECTORY_PLUGIN_PATH
#error "PJ_TRAJECTORY_PLUGIN_PATH must be defined"
#endif

namespace {

struct Fixture {
  PJ::ToolboxLibrary library;
  PJ::ToolboxHandle handle;
  PJ::testing::ToolboxTestStore store;
  PJ::ServiceRegistryBuilder registry;

  Fixture(PJ::ToolboxLibrary&& loaded, PJ::ToolboxHandle&& created)
      : library(std::move(loaded)), handle(std::move(created)) {}

  void bind() {
    registry.registerService<PJ::sdk::ToolboxHostService>(store.makeHost());
    registry.registerService<PJ::sdk::ToolboxRuntimeHostService>(store.makeRuntimeHost());
    ASSERT_TRUE(handle.bind(registry.view()));
  }
};

Fixture makeFixture() {
  auto library = PJ::ToolboxLibrary::load(PJ_TRAJECTORY_PLUGIN_PATH);
  if (!library) {
    throw std::runtime_error(library.error());
  }
  auto handle = library->createHandle();
  return Fixture(std::move(*library), std::move(handle));
}

constexpr const char* kConfig = R"({
  "position_kind": 1, "axes": 1, "length_unit": 3, "length_scale": "0.5",
  "geo_unit": 3, "geo_scale": "1e-7",
  "pos_fields": [{"dataset": "flight", "path": "gps/lat"}, {"dataset": "flight", "path": "gps/lon"},
                 {"dataset": "flight", "path": "gps/alt"}],
  "attitude_kind": 2,
  "att_fields": [{"dataset": "flight", "path": "att/roll"}, {"dataset": "flight", "path": "att/pitch"},
                 {"dataset": "flight", "path": "att/yaw"}, {"dataset": "", "path": ""}],
  "angle_unit": 1, "angle_scale": "1",
  "origin_mode": 2, "origin": ["25.0", "121.5", "10"],
  "anchor_length_unit": 0, "anchor_length_scale": "1", "anchor_geo_unit": 1, "anchor_geo_scale": "1",
  "range": [1000, 10000], "time_style": 1,
  "vehicle_axes": 1, "vehicle_model": 2, "model_size": "2.5", "world_frame": "map", "world_select": "", "name": "flight1"
})";

TEST(TrajectoryPlugin, ConfigRoundTripsBeforeAnyDataIsLoaded) {
  auto fixture = makeFixture();
  fixture.bind();
  ASSERT_TRUE(fixture.handle.loadConfig(kConfig));
  std::string saved;
  ASSERT_TRUE(fixture.handle.saveConfig(saved));
  EXPECT_EQ(nlohmann::json::parse(saved), nlohmann::json::parse(kConfig));
}

TEST(TrajectoryPlugin, RejectsMalformedConfig) {
  auto fixture = makeFixture();
  fixture.bind();
  EXPECT_FALSE(fixture.handle.loadConfig("not json"));
  EXPECT_FALSE(fixture.handle.loadConfig(R"({"pos_fields": 3})"));
}

TEST(TrajectoryPlugin, DialogShowsSettingsAndDisablesCreateWithoutData) {
  auto fixture = makeFixture();
  fixture.bind();
  ASSERT_TRUE(fixture.handle.loadConfig(kConfig));
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  const auto data = nlohmann::json::parse(dialog.widget_data());
  EXPECT_TRUE(data.at("position_kind_radio1").at("checked").get<bool>());
  EXPECT_FALSE(data.at("position_kind_radio0").at("checked").get<bool>());
  EXPECT_EQ(data.at("world_frame_edit").at("text"), "map");
  EXPECT_EQ(data.at("world_combo").at("items"), nlohmann::json::array({"New"}));
  EXPECT_EQ(data.at("world_combo").at("current_index"), 0);
  EXPECT_TRUE(data.at("world_frame_edit").at("visible").get<bool>());
  EXPECT_FALSE(data.at("anchor_label").at("visible").get<bool>());
  EXPECT_TRUE(data.at("origin_mode_radio2").at("visible").get<bool>());
  EXPECT_TRUE(data.at("origin_mode_radio2").at("checked").get<bool>());
  EXPECT_EQ(data.at("origin1_label").at("text"), "Anchor latitude");
  // The custom anchor has its own units: here degE7 and mm, while the input uses Custom and ft.
  EXPECT_TRUE(data.at("anchor_geo_unit_radio1").at("checked").get<bool>());
  EXPECT_TRUE(data.at("anchor_geo_unit_radio1").at("visible").get<bool>());
  EXPECT_EQ(data.at("anchor_geo_scale_edit").at("text"), "1e-07");
  EXPECT_TRUE(data.at("anchor_length_unit_radio0").at("checked").get<bool>());
  EXPECT_EQ(data.at("anchor_length_scale_edit").at("text"), "0.001");
  EXPECT_EQ(data.at("anchor_length_unit_label").at("text"), "Altitude unit");
  EXPECT_EQ(data.at("range_slider").at("range_lower"), 1000);
  EXPECT_FALSE(data.at("range_slider").at("enabled").get<bool>());
  EXPECT_TRUE(data.at("positionGroup").at("drop_target").get<bool>());
  EXPECT_EQ(data.at("pos1_label").at("text"), "Latitude");
  EXPECT_FALSE(data.at("axes_radio0").at("visible").get<bool>());
  EXPECT_TRUE(data.at("angle_unit_radio1").at("checked").get<bool>());
  // A preset shows its factor and locks the box; Custom shows the user's number and unlocks it.
  EXPECT_TRUE(data.at("geo_unit_radio3").at("checked").get<bool>());
  EXPECT_TRUE(data.at("geo_scale_edit").at("visible").get<bool>());
  EXPECT_TRUE(data.at("geo_scale_edit").at("enabled").get<bool>());
  EXPECT_FALSE(data.at("geo_scale_edit").at("read_only").get<bool>());
  EXPECT_EQ(data.at("geo_scale_edit").at("text"), "1e-7");
  EXPECT_EQ(data.at("length_scale_edit").at("text"), "0.3048");
  EXPECT_FALSE(data.at("length_scale_edit").at("enabled").get<bool>());
  EXPECT_TRUE(data.at("length_scale_edit").at("read_only").get<bool>());
  EXPECT_EQ(data.at("angle_scale_edit").at("text"), "0.01745329252");
  EXPECT_FALSE(data.at("angle_scale_edit").at("enabled").get<bool>());
  EXPECT_TRUE(data.at("angle_scale_edit").at("read_only").get<bool>());
  EXPECT_EQ(data.at("length_unit_label").at("text"), "Altitude unit");
  EXPECT_EQ(data.at("att1_label").at("text"), "Roll");
  EXPECT_TRUE(data.at("origin1_edit").at("visible").get<bool>());
  EXPECT_TRUE(data.at("vehicle_model_radio2").at("checked").get<bool>());
  EXPECT_TRUE(data.at("model_size_edit").at("visible").get<bool>());
  EXPECT_EQ(data.at("model_size_edit").at("text"), "2.5");
  EXPECT_EQ(data.at("pos1_edit").at("text"), "flight:gps/lat");
  EXPECT_TRUE(data.at("pos1_edit").at("drop_target").get<bool>());
  EXPECT_TRUE(data.at("att3_edit").at("visible").get<bool>());
  EXPECT_TRUE(data.at("att4_edit").at("drop_target").get<bool>());
  EXPECT_FALSE(data.at("att4_edit").at("visible").get<bool>());
}

TEST(TrajectoryPlugin, CartesianFieldsAreNamedAfterTheChosenAxes) {
  for (const auto& [axes, x_label, y_label, anchor_z_label] :
       {std::tuple{0, "X (north)", "Y (east)", "Anchor Z (down)"},
        std::tuple{1, "X (east)", "Y (north)", "Anchor Z (up)"}}) {
    auto fixture = makeFixture();
    fixture.bind();
    auto config = nlohmann::json::parse(kConfig);
    config["position_kind"] = 0;
    config["axes"] = axes;
    ASSERT_TRUE(fixture.handle.loadConfig(config.dump()));
    auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
    const auto data = nlohmann::json::parse(dialog.widget_data());
    EXPECT_EQ(data.at("pos1_label").at("text"), x_label);
    EXPECT_EQ(data.at("pos2_label").at("text"), y_label);
    EXPECT_EQ(data.at("origin3_label").at("text"), anchor_z_label);
  }
}

TEST(TrajectoryPlugin, ModelSizeFollowsTheModelUntilTheUserTypesOne) {
  auto fixture = makeFixture();
  fixture.bind();
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  const auto size = [&]() { return nlohmann::json::parse(dialog.widget_data()).at("model_size_edit").at("text"); };
  ASSERT_TRUE(dialog.sendEvent("vehicle_model_radio2", PJ::WidgetEventBuilder::toggled(true)));
  EXPECT_EQ(size(), "10");
  ASSERT_TRUE(dialog.sendEvent("vehicle_model_radio1", PJ::WidgetEventBuilder::toggled(true)));
  EXPECT_EQ(size(), "5");
  (void)dialog.sendEvent("model_size_edit", PJ::WidgetEventBuilder::textChanged("3"));
  ASSERT_TRUE(dialog.sendEvent("vehicle_model_radio2", PJ::WidgetEventBuilder::toggled(true)));
  EXPECT_EQ(size(), "3");
}

TEST(TrajectoryPlugin, DropOutsideTheCatalogLeavesTheFieldEmpty) {
  auto fixture = makeFixture();
  fixture.bind();
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  ASSERT_TRUE(dialog.sendEvent("pos1_edit", PJ::WidgetEventBuilder::itemsDropped({"gps/lat"}, {7})));
  const auto data = nlohmann::json::parse(dialog.widget_data());
  EXPECT_EQ(data.at("pos1_edit").at("text"), "");
  EXPECT_EQ(data.at("status_label").at("text"), "Error: cannot tell which dataset 'gps/lat' belongs to");
}

TEST(TrajectoryPlugin, DropOfMoreSeriesThanFieldsIsRefused) {
  auto fixture = makeFixture();
  fixture.bind();
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  ASSERT_TRUE(
      dialog.sendEvent("pos1_edit", PJ::WidgetEventBuilder::itemsDropped({"a/x", "a/y", "a/z", "a/w"}, {1, 1, 1, 1})));
  const auto data = nlohmann::json::parse(dialog.widget_data());
  EXPECT_EQ(data.at("status_label").at("text"), "Error: drop at most 3 series here");
}

TEST(TrajectoryPlugin, DropOnAGroupNeedsAnAttitudeType) {
  auto fixture = makeFixture();
  fixture.bind();
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  ASSERT_TRUE(dialog.sendEvent("attitudeGroup", PJ::WidgetEventBuilder::itemsDropped({"a/x"}, {1})));
  const auto data = nlohmann::json::parse(dialog.widget_data());
  EXPECT_EQ(data.at("status_label").at("text"), "Error: choose an attitude type first");
}

}  // namespace
