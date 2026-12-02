// SPDX-License-Identifier: MIT

#include "../mavlink_dialog.hpp"

#include <gtest/gtest.h>

namespace {

using mavlink_detail::ConnectionConfig;
using mavlink_detail::MavlinkDialog;

constexpr const char* kMissingPort = "PJ_TEST_NO_SUCH_PORT";

nlohmann::json widgets(MavlinkDialog& dialog) {
  return nlohmann::json::parse(dialog.widget_data());
}

TEST(MavlinkDialogTest, RestoringAMissingSerialPortKeepsItsName) {
  MavlinkDialog dialog;
  ASSERT_TRUE(dialog.loadConfig(R"({"transport": 1, "serial_port": "PJ_TEST_NO_SUCH_PORT"})"));

  EXPECT_EQ(ConnectionConfig::fromJson(dialog.saveConfig()).serial_port, kMissingPort);

  const auto combo = widgets(dialog).at("portCombo");
  const auto& items = combo.at("items");
  ASSERT_FALSE(items.empty());
  EXPECT_EQ(items.back(), std::string(kMissingPort) + " (not found)");
  EXPECT_EQ(combo.at("current_index"), static_cast<int>(items.size()) - 1);
}

TEST(MavlinkDialogTest, SelectingTheMissingPortEntryKeepsItsName) {
  MavlinkDialog dialog;
  ASSERT_TRUE(dialog.loadConfig(R"({"transport": 1, "serial_port": "PJ_TEST_NO_SUCH_PORT"})"));
  const auto items = widgets(dialog).at("portCombo").at("items");

  dialog.onIndexChanged("portCombo", static_cast<int>(items.size()) - 1);
  EXPECT_EQ(ConnectionConfig::fromJson(dialog.saveConfig()).serial_port, kMissingPort);
}

TEST(MavlinkDialogTest, HighStandardBaudIsSelectable) {
  MavlinkDialog dialog;
  ASSERT_TRUE(dialog.loadConfig(R"({"transport": 1, "baud": 921600})"));
  const auto combo = widgets(dialog).at("baudCombo");
  EXPECT_EQ(combo.at("items").at(combo.at("current_index").get<size_t>()), "921600");
}

TEST(MavlinkDialogTest, NonStandardBaudIsShownInOrderAndKept) {
  MavlinkDialog dialog;
  ASSERT_TRUE(dialog.loadConfig(R"({"transport": 1, "baud": 250000})"));
  const auto combo = widgets(dialog).at("baudCombo");
  const auto& items = combo.at("items");
  const auto index = combo.at("current_index").get<size_t>();
  EXPECT_EQ(items.at(index), "250000");
  EXPECT_EQ(items.at(index - 1), "230400");
  EXPECT_EQ(items.at(index + 1), "460800");

  dialog.onIndexChanged("baudCombo", static_cast<int>(index + 1));
  EXPECT_EQ(ConnectionConfig::fromJson(dialog.saveConfig()).baud, 460800);
  // The combo still shows the list it was given; picking 250000 again maps to 250000.
  dialog.onIndexChanged("baudCombo", static_cast<int>(index));
  EXPECT_EQ(ConnectionConfig::fromJson(dialog.saveConfig()).baud, 250000);
}

TEST(MavlinkDialogTest, SerialPortNotPresentIsNotFound) {
  EXPECT_FALSE(mavlink_detail::findSerialPort(kMissingPort).has_value());
}

}  // namespace
