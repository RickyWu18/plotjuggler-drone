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

TEST(MavlinkDialogTest, OffListEntriesSurviveARerender) {
  MavlinkDialog dialog;
  ASSERT_TRUE(dialog.loadConfig(R"({"transport": 1, "baud": 250000, "serial_port": "PJ_TEST_NO_SUCH_PORT"})"));
  const auto before = widgets(dialog);
  dialog.onIndexChanged("baudCombo", before.at("baudCombo").at("current_index").get<int>() + 1);
  dialog.onIndexChanged("portCombo", 0);
  ASSERT_TRUE(dialog.onToggled("radioSerial", true));  // the host re-renders after a true return

  const auto after = widgets(dialog);
  EXPECT_EQ(after.at("baudCombo").at("items"), before.at("baudCombo").at("items"));
  EXPECT_EQ(after.at("portCombo").at("items"), before.at("portCombo").at("items"));
}

TEST(MavlinkChoicesTest, MissingSavedPortIsAppendedAndMarked) {
  const std::vector<pj_drone::io::SerialPortInfo> present = {{"COM1", "\\\\.\\COM1"}, {"COM3", "\\\\.\\COM3"}};
  const auto choices = mavlink_detail::portChoices(present, "COM7");
  EXPECT_EQ(choices.values, (std::vector<std::string>{"COM1", "COM3", "COM7"}));
  EXPECT_EQ(choices.labels, (std::vector<std::string>{"COM1", "COM3", "COM7 (not found)"}));
  EXPECT_EQ(choices.indexOf("COM7"), 2);
}

TEST(MavlinkChoicesTest, PresentSavedPortIsNotDuplicated) {
  const std::vector<pj_drone::io::SerialPortInfo> present = {{"COM1", "\\\\.\\COM1"}, {"COM3", "\\\\.\\COM3"}};
  const auto choices = mavlink_detail::portChoices(present, "COM3");
  EXPECT_EQ(choices.labels, (std::vector<std::string>{"COM1", "COM3"}));
  EXPECT_EQ(choices.indexOf("COM3"), 1);
}

TEST(MavlinkChoicesTest, StandardBaudIsNotDuplicated) {
  const auto choices = mavlink_detail::baudChoices(57600);
  EXPECT_EQ(std::count(choices.values.begin(), choices.values.end(), 57600), 1);
  EXPECT_EQ(choices.values.size(), 11U);
}

TEST(MavlinkChoicesTest, OutOfRangeIndexHasNoValue) {
  const auto choices = mavlink_detail::baudChoices(57600);
  EXPECT_FALSE(choices.at(-1).has_value());
  EXPECT_FALSE(choices.at(static_cast<int>(choices.values.size())).has_value());
}

}  // namespace
