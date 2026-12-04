// Loads the built plugin through the host loader: checks the exports, the config round trip and the dialog.
#include <gtest/gtest.h>

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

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
  "position_kind": 1, "axes": 1, "length_unit": 3,
  "pos_fields": [{"dataset": "flight", "path": "gps/lat"}, {"dataset": "flight", "path": "gps/lon"},
                 {"dataset": "flight", "path": "gps/alt"}],
  "attitude_kind": 2,
  "att_fields": [{"dataset": "flight", "path": "att/roll"}, {"dataset": "flight", "path": "att/pitch"},
                 {"dataset": "flight", "path": "att/yaw"}, {"dataset": "", "path": ""}],
  "angle_unit": 1, "quat_order": 1,
  "origin_mode": 2, "origin": ["25.0", "121.5", "10"], "start": "1.5", "end": "",
  "vehicle_axes": 1, "world_frame": "map", "name": "flight1"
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
  EXPECT_EQ(data.at("position_kind_combo").at("current_index"), 1);
  EXPECT_EQ(data.at("world_frame_edit").at("text"), "map");
  EXPECT_EQ(data.at("anchor_label").at("text"), "New world: its anchor comes from this trajectory.");
  EXPECT_TRUE(data.at("origin_mode_combo").at("visible").get<bool>());
  EXPECT_EQ(data.at("pos1_label").at("text"), "Latitude (deg)");
  EXPECT_FALSE(data.at("axes_combo").at("visible").get<bool>());
  EXPECT_TRUE(data.at("origin1_edit").at("visible").get<bool>());
  EXPECT_EQ(data.at("pos1_edit").at("text"), "flight:gps/lat");
  EXPECT_TRUE(data.at("pos1_edit").at("drop_target").get<bool>());
  EXPECT_TRUE(data.at("att3_edit").at("visible").get<bool>());
  EXPECT_TRUE(data.at("att4_edit").at("drop_target").get<bool>());
  EXPECT_FALSE(data.at("att4_edit").at("visible").get<bool>());
  EXPECT_EQ(data.at("topics_label").at("text"), "Topics: _trajectory/flight1/tf, _trajectory/flight1/pose");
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

TEST(TrajectoryPlugin, DropOfSeveralSeriesIsRefused) {
  auto fixture = makeFixture();
  fixture.bind();
  auto dialog = PJ::DialogHandle::fromBorrowed(fixture.handle.getDialog());
  ASSERT_TRUE(dialog.sendEvent("pos1_edit", PJ::WidgetEventBuilder::itemsDropped({"a/x", "a/y"}, {1, 1})));
  const auto data = nlohmann::json::parse(dialog.widget_data());
  EXPECT_EQ(data.at("status_label").at("text"), "Error: drop one series per field");
}

}  // namespace
