// SPDX-License-Identifier: MIT

#include "../ardupilot_dialog.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;
using nlohmann::json;

class LogBuilder {
 public:
  LogBuilder() {
    bytes_ = {0xA3, 0x95, 128, 162, 88};
    putString("FILE", 4);
    putString("NIBZ", 16);
    putString("FileName,Offset,Length,Data", 64);
  }

  LogBuilder& chunk(const std::string& name, uint32_t offset, const std::string& data) {
    bytes_.insert(bytes_.end(), {0xA3, 0x95, 162});
    putString(name, 16);
    for (int i = 0; i < 4; i++) {
      bytes_.push_back(static_cast<uint8_t>(offset >> (8 * i)));
    }
    bytes_.push_back(static_cast<uint8_t>(data.size()));
    putString(data, 64);
    return *this;
  }

  void write(const fs::path& path) const {
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(bytes_.data()), static_cast<std::streamsize>(bytes_.size()));
  }

 private:
  void putString(const std::string& s, size_t width) {
    for (size_t i = 0; i < width; i++) {
      bytes_.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : uint8_t{0});
    }
  }

  std::vector<uint8_t> bytes_;
};

std::string readAll(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

class ArdupilotDialogExport : public ::testing::Test {
 protected:
  void SetUp() override {
    root = fs::temp_directory_path() / "pj_drone_ardupilot_dialog_test";
    fs::remove_all(root);
    fs::create_directories(root / "out");
  }
  void TearDown() override {
    std::error_code ec;
    fs::remove_all(root, ec);
  }

  void open(const LogBuilder& log) {
    log.write(root / "flight.bin");
    dialog.setFilePath((root / "flight.bin").string());
  }
  void openThreeVersions() {
    open(LogBuilder().chunk("a.lua", 0, "first").chunk("a.lua", 0, "the longest").chunk("a.lua", 0, "last"));
  }
  bool exportTo(const std::string& button) {
    return dialog.onFolderSelected(button, (root / "out").string());
  }
  json widgets() {
    return json::parse(dialog.widget_data());
  }
  std::string status() {
    return widgets()["labelStatus"]["label"].get<std::string>();
  }

  fs::path root;
  ardupilot_detail::ArdupilotDialog dialog;
};

TEST_F(ArdupilotDialogExport, EachFileIsOneRowShowingItsLargestVersionAtFirst) {
  openThreeVersions();
  const json table = widgets()["tableFiles"];
  EXPECT_EQ(table["headers"], json({"Filename", "Version", "Size", "Status"}));
  EXPECT_EQ(table["rows"], json::parse(R"([["a.lua", "2/3", "11 bytes", "OK"]])"));
  EXPECT_EQ(table["column_values"].size(), 2U);  // Version and Size sort by number
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
}

TEST_F(ArdupilotDialogExport, SelectingOneFileShowsItsVersionsAndTheButtonsStopAtBothEnds) {
  openThreeVersions();
  EXPECT_FALSE(dialog.onClicked("btnVersionNext"));
  ASSERT_TRUE(dialog.onSelectionChanged("tableFiles", {"a.lua"}));
  EXPECT_TRUE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_EQ(widgets()["labelVersionNumber"]["label"], "2/3");

  EXPECT_TRUE(dialog.onClicked("btnVersionNext"));
  EXPECT_FALSE(dialog.onClicked("btnVersionNext"));
  EXPECT_EQ(widgets()["labelVersionNumber"]["label"], "3/3");
  EXPECT_FALSE(widgets()["btnVersionNext"]["enabled"].get<bool>());
  EXPECT_NE(widgets()["labelVersionInfo"]["label"].get<std::string>().find("Size: 4 bytes"), std::string::npos);

  EXPECT_TRUE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_TRUE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_FALSE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_EQ(widgets()["labelVersionNumber"]["label"], "1/3");

  dialog.onSelectionChanged("tableFiles", {});
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_EQ(widgets()["tableFiles"]["rows"][0][1], "1/3");
}

TEST_F(ArdupilotDialogExport, SelectingSeveralFilesHidesTheVersionsButKeepsTheChoice) {
  open(LogBuilder().chunk("a.lua", 0, "1").chunk("a.lua", 0, "22").chunk("b.lua", 0, "b"));
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  EXPECT_TRUE(dialog.onClicked("btnVersionPrevious"));
  dialog.onSelectionChanged("tableFiles", {"a.lua", "b.lua"});
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_FALSE(dialog.onClicked("btnVersionNext"));
  EXPECT_TRUE(exportTo("btnExportSelected"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "1");
  EXPECT_EQ(readAll(root / "out" / "b.lua"), "b");
}

TEST_F(ArdupilotDialogExport, ExportingHidesTheVersionsAndClearsTheSelection) {
  openThreeVersions();
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  EXPECT_EQ(widgets()["tableFiles"]["selected_items"], json::parse(R"(["a.lua"])"));
  EXPECT_TRUE(exportTo("btnExportSelected"));
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_TRUE(widgets()["tableFiles"]["selected_items"].empty());
}

TEST_F(ArdupilotDialogExport, OnlyTheChosenVersionIsExportedUnderTheFileName) {
  openThreeVersions();
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  dialog.onClicked("btnVersionNext");
  EXPECT_TRUE(exportTo("btnExportSelected"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "last");
  EXPECT_EQ(status().find("Exported 1 file(s)"), 0U);
}

TEST_F(ArdupilotDialogExport, VersionsWithoutTheirHeadAreHidden) {
  open(LogBuilder().chunk("a.lua", 0, "whole").chunk("a.lua", 64, "a longer tail").chunk("a.lua", 0, "x"));
  EXPECT_EQ(widgets()["tableFiles"]["rows"][0], json({"a.lua", "1/2", "5 bytes", "OK"}));
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  EXPECT_TRUE(dialog.onClicked("btnVersionNext"));
  EXPECT_TRUE(exportTo("btnExportAll"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "x");
}

TEST_F(ArdupilotDialogExport, VersionsThatRepeatAContentAreHidden) {
  open(LogBuilder().chunk("a.lua", 0, "same").chunk("a.lua", 0, "x").chunk("a.lua", 0, "same"));
  EXPECT_EQ(widgets()["tableFiles"]["rows"][0], json({"a.lua", "2/2", "4 bytes", "OK"}));
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  EXPECT_TRUE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_FALSE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_TRUE(exportTo("btnExportAll"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "x");
}

TEST_F(ArdupilotDialogExport, AHeadlessRepeatNeverHidesTheVersionThatCanBeExported) {
  open(LogBuilder().chunk("a.lua", 0, "same").chunk("a.lua", 64, "same"));
  EXPECT_EQ(widgets()["tableFiles"]["rows"][0], json({"a.lua", "1/1", "4 bytes", "OK"}));
}

TEST_F(ArdupilotDialogExport, FilesWithoutAUsableVersionAreNotListed) {
  open(LogBuilder().chunk("empty.lua", 0, "").chunk("good.lua", 0, "x").chunk("headless.lua", 64, "tail"));
  EXPECT_EQ(widgets()["tableFiles"]["rows"], json::parse(R"([["good.lua", "1/1", "1 bytes", "OK"]])"));
}

TEST_F(ArdupilotDialogExport, AFileWithAnUnsafeNameIsListedButNotExported) {
  open(LogBuilder().chunk("../up.lua", 0, "x"));
  const json table = widgets()["tableFiles"];
  EXPECT_EQ(table["rows"], json::parse(R"([["../up.lua", "1/1", "1 bytes", "Cannot export"]])"));
  EXPECT_NE(table["cell_tooltips"].dump().find("unsafe file name"), std::string::npos);
  dialog.onSelectionChanged("tableFiles", {"../up.lua"});
  EXPECT_NE(widgets()["labelVersionInfo"]["label"].get<std::string>().find("unsafe file name"), std::string::npos);
  EXPECT_FALSE(widgets()["btnExportSelected"]["enabled"].get<bool>());
  EXPECT_FALSE(widgets()["btnExportAll"]["enabled"].get<bool>());
  EXPECT_FALSE(exportTo("btnExportAll"));
  EXPECT_FALSE(fs::exists(root / "up.lua"));
}

TEST_F(ArdupilotDialogExport, NothingIsWrittenUntilAConflictIsDecided) {
  open(LogBuilder().chunk("a.lua", 0, "1").chunk("a.lua", 0, "22").chunk("b.lua", 0, "b"));
  std::ofstream(root / "out" / "a.lua") << "mine";
  dialog.onSelectionChanged("tableFiles", {"a.lua"});

  EXPECT_TRUE(exportTo("btnExportAll"));
  EXPECT_TRUE(widgets()["groupConflict"]["visible"].get<bool>());
  EXPECT_FALSE(widgets()["btnExportAll"]["enabled"].get<bool>());
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_FALSE(dialog.onClicked("btnVersionPrevious"));
  EXPECT_FALSE(fs::exists(root / "out" / "b.lua"));

  EXPECT_TRUE(dialog.onClicked("btnConflictCancel"));
  EXPECT_FALSE(widgets()["groupConflict"]["visible"].get<bool>());
  EXPECT_TRUE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_FALSE(fs::exists(root / "out" / "b.lua"));

  exportTo("btnExportAll");
  EXPECT_TRUE(dialog.onClicked("btnConflictSkip"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "mine");
  EXPECT_EQ(readAll(root / "out" / "b.lua"), "b");
  EXPECT_NE(status().find("Skipped (already exist):\na.lua"), std::string::npos);

  exportTo("btnExportAll");
  EXPECT_TRUE(dialog.onClicked("btnConflictOverwrite"));
  EXPECT_EQ(readAll(root / "out" / "a.lua"), "22");
}

TEST_F(ArdupilotDialogExport, OpeningAnotherLogDropsTheSelectionAndTheVersionPanel) {
  openThreeVersions();
  dialog.onSelectionChanged("tableFiles", {"a.lua"});
  LogBuilder().chunk("a.lua", 0, "other").write(root / "other.bin");
  dialog.setFilePath((root / "other.bin").string());
  EXPECT_EQ(widgets()["tableFiles"]["rows"][0][1], "1/1");
  EXPECT_FALSE(widgets()["groupVersion"]["visible"].get<bool>());
  EXPECT_FALSE(exportTo("btnExportSelected"));
}

}  // namespace
