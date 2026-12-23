#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

using namespace pj_drone::ardupilot;

namespace {

namespace fs = std::filesystem;

void putChunk(std::vector<uint8_t>& out, const std::string& name, uint32_t offset, const std::string& data) {
  const auto put_str = [&out](const std::string& s, size_t width) {
    for (size_t i = 0; i < width; i++) {
      out.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : uint8_t{0});
    }
  };
  out.insert(out.end(), {0xA3, 0x95, 162});
  put_str(name, 16);
  for (int i = 0; i < 4; i++) {
    out.push_back(static_cast<uint8_t>(offset >> (8 * i)));
  }
  out.push_back(static_cast<uint8_t>(data.size()));
  put_str(data, 64);
}

std::vector<uint8_t> buildLog(const std::vector<std::pair<std::string, std::string>>& files) {
  std::vector<uint8_t> log = {0xA3, 0x95, 128, 162, 88};
  const auto put_str = [&log](const std::string& s, size_t width) {
    for (size_t i = 0; i < width; i++) {
      log.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : uint8_t{0});
    }
  };
  put_str("FILE", 4);
  put_str("NIBZ", 16);
  put_str("FileName,Offset,Length,Data", 64);
  for (const auto& [name, content] : files) {
    putChunk(log, name, 0, content);
  }
  return log;
}

std::vector<EmbeddedFile> scanFiles(const std::vector<uint8_t>& log) {
  FileCollector files;
  walk({log.data(), log.size()}, {&files});
  return files.take();
}

std::vector<ExportItem> defaultItems(const std::vector<EmbeddedFile>& files) {
  std::vector<ExportItem> items;
  for (const EmbeddedFile& file : files) {
    items.push_back({file.name, defaultVersion(file)});
  }
  return items;
}

void writeBytes(const fs::path& path, const std::vector<uint8_t>& bytes) {
  std::ofstream out(path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

std::string readAll(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream content;
  content << in.rdbuf();
  return content.str();
}

class ExportFixtureNew : public ::testing::Test {
 protected:
  void SetUp() override {
    root = fs::temp_directory_path() / "pj_drone_ardupilot_export_test";
    std::error_code ec;
    fs::remove_all(root, ec);
    fs::create_directories(root / "out");
    log_path = root / "flight.bin";
  }
  void TearDown() override {
    std::error_code ec;
    fs::remove_all(root, ec);
  }

  std::vector<EmbeddedFile> scan(const std::vector<std::pair<std::string, std::string>>& files) {
    const auto log = buildLog(files);
    writeBytes(log_path, log);
    return scanFiles(log);
  }

  fs::path root;
  fs::path log_path;
};

}  // namespace

TEST_F(ExportFixtureNew, ExportKeepsSubdirectories) {
  const auto files = scan({{"@SYS/crash.bin", "abc"}});
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  EXPECT_TRUE(result.failed.empty());
  EXPECT_EQ(readAll(root / "out" / "@SYS" / "crash.bin"), "abc");
  EXPECT_FALSE(fs::exists(root / "out" / "@SYS" / "crash.bin.part"));
}

TEST(EmbeddedFileToolsNew, IsSafeExportNameRejectsUnsafeNames) {
  EXPECT_TRUE(isSafeExportName("@SYS/a.txt"));
  EXPECT_TRUE(isSafeExportName("plain.bin"));

  for (const char* bad :
       {"",
        "../evil.bin",
        "a/../../evil.bin",
        "..",
        ".",
        "/abs.bin",
        "\\abs.bin",
        "a\\..\\..\\x",
        "C:\\evil.bin",
        "C:evil.bin",
        "a:stream",
        "dir/",
        "a//b",
        "con",
        "NUL.txt",
        "lpt1",
        ".. /evil.bin",
        "a/. ./x",
        "...",
        " ",
        "con.",
        "a<b",
        "a|b",
        "a?b",
        "a*b",
        "tab\there"}) {
    EXPECT_FALSE(isSafeExportName(bad)) << bad;
  }
  EXPECT_FALSE(isSafeExportName(fs::absolute("evil_abs.bin").string()));
  EXPECT_FALSE(isSafeExportName(std::string("nul\0x", 5)));
}

TEST_F(ExportFixtureNew, TrailingDotsAndSpacesAreRemovedFromTheTarget) {
  // The 16-byte FileName field cuts "follow_target_a.lua" right after the dot.
  const auto files = scan({{"follow_target_a.", "lua"}, {"dir. /x. .", "nested"}});
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 2U);
  EXPECT_TRUE(result.failed.empty());
  EXPECT_EQ(readAll(root / "out" / "follow_target_a"), "lua");
  EXPECT_EQ(readAll(root / "out" / "dir" / "x"), "nested");
  EXPECT_EQ(findExportConflicts({"follow_target_a."}, root / "out"), std::vector<std::string>{"follow_target_a."});
}

TEST_F(ExportFixtureNew, NamesThatDifferOnlyInTrailingDotsAreReportedNotOverwritten) {
  const auto files = scan({{"x", "one"}, {"x.", "two"}});
  ASSERT_EQ(files.size(), 2U);
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 0U);
  EXPECT_EQ(result.failed.size(), 2U);
  EXPECT_FALSE(fs::exists(root / "out" / "x"));
}

TEST_F(ExportFixtureNew, UnsafeNameIsReportedAndNothingEscapes) {
  const auto files = scan({{"../evil.bin", "x"}, {"ok.bin", "y"}});
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  ASSERT_EQ(result.failed.size(), 1U);
  EXPECT_EQ(result.failed[0].name, "../evil.bin");
  EXPECT_FALSE(fs::exists(root / "evil.bin"));
}

TEST_F(ExportFixtureNew, ExistingFileIsOverwrittenOrSkippedAccordingToPolicy) {
  const auto files = scan({{"a.bin", "new"}});
  writeBytes(root / "out" / "a.bin", {'o', 'l', 'd'});

  EXPECT_EQ(
      findExportConflicts({"a.bin", "new.bin", "../flight.bin"}, root / "out"), std::vector<std::string>{"a.bin"});

  auto skipped = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kSkipExisting);
  EXPECT_EQ(skipped.exported, 0U);
  EXPECT_EQ(skipped.skipped, std::vector<std::string>{"a.bin"});
  EXPECT_EQ(readAll(root / "out" / "a.bin"), "old");

  auto overwritten = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(overwritten.exported, 1U);
  EXPECT_EQ(readAll(root / "out" / "a.bin"), "new");
}

TEST_F(ExportFixtureNew, ExistingPartFileOfTheUserIsLeftAlone) {
  const auto files = scan({{"a.bin", "data"}});
  writeBytes(root / "out" / "a.bin.part", {'m', 'i', 'n', 'e'});

  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  EXPECT_EQ(readAll(root / "out" / "a.bin"), "data");
  EXPECT_EQ(readAll(root / "out" / "a.bin.part"), "mine");
  EXPECT_FALSE(fs::exists(root / "out" / "a.bin.1.part"));
}

TEST_F(ExportFixtureNew, ChangedLogIsRefused) {
  const auto files = scan({{"a.bin", "first"}});
  writeBytes(log_path, buildLog({{"a.bin", "other"}}));  // same name, different content

  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 0U);
  ASSERT_EQ(result.failed.size(), 1U);
  EXPECT_FALSE(fs::exists(root / "out" / "a.bin"));
}

TEST_F(ExportFixtureNew, TruncatedLogIsRefusedWithoutReadingPastTheEnd) {
  const auto files = scan({{"a.bin", "abc"}, {"b.bin", "defgh"}});
  auto log = buildLog({{"a.bin", "abc"}, {"b.bin", "defgh"}});
  // A FILE record is 88 bytes with the 64-byte Data field starting at byte 24, so cutting 62 bytes leaves only 2 of
  // the 5 bytes of "defgh": the last chunk now ends beyond the end of the log.
  log.resize(log.size() - 62);
  writeBytes(log_path, log);

  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  ASSERT_EQ(result.failed.size(), 1U);
  EXPECT_EQ(result.failed[0].name, "b.bin");
  EXPECT_FALSE(fs::exists(root / "out" / "b.bin"));
  EXPECT_FALSE(fs::exists(root / "out" / "b.bin.part"));
}

TEST_F(ExportFixtureNew, ChunksAreCheckedAtTheirScannedPositionsNotFoundAgain) {
  const auto files = scan({{"a.bin", "abc"}});
  auto log = buildLog({{"a.bin", "abc"}});
  log.insert(log.begin(), 0);  // same records, but every recorded position now points one byte too early
  writeBytes(log_path, log);

  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 0U);
  EXPECT_EQ(result.failed.size(), 1U);
  EXPECT_FALSE(fs::exists(root / "out" / "a.bin"));
}

TEST_F(ExportFixtureNew, UnsetDigestNeverMatchesAnOutOfRangeChunk) {
  auto files = scan({{"a.bin", "abc"}});
  FileVersion& version = files[0].versions.at(0);
  version.sha256.clear();  // an unset digest must not equal the empty "chunk outside the log" result
  version.chunks[0].log_pos = size_t{1} << 30;
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 0U);
  EXPECT_EQ(result.failed.size(), 1U);
}

TEST_F(ExportFixtureNew, FileWithoutItsHeadIsNotExported) {
  auto log = buildLog({});
  putChunk(log, "gap.bin", 100, "bbbb");  // bytes 0..100 were never logged
  putChunk(log, "ok.bin", 0, "fine");
  writeBytes(log_path, log);
  const auto files = scanFiles(log);
  ASSERT_EQ(files.size(), 2U);

  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  ASSERT_EQ(result.failed.size(), 1U);
  EXPECT_EQ(result.failed[0].name, "gap.bin");
  EXPECT_FALSE(fs::exists(root / "out" / "gap.bin"));
  EXPECT_FALSE(fs::exists(root / "out" / "gap.bin.part"));
  EXPECT_EQ(readAll(root / "out" / "ok.bin"), "fine");
}

TEST_F(ExportFixtureNew, ExactlyTheRequestedVersionIsExported) {
  const std::vector<std::string> contents = {"first", "the longest", "last"};
  const auto files = scan({{"a.bin", contents[0]}, {"a.bin", contents[1]}, {"a.bin", contents[2]}});
  ASSERT_EQ(files.size(), 1U);
  ASSERT_EQ(files[0].versions.size(), contents.size());
  for (size_t i = 0; i < contents.size(); i++) {
    const auto result = exportEmbeddedFiles(
        log_path, {{files[0].name, &files[0].versions[i]}}, root / "out", OverwritePolicy::kOverwrite);
    EXPECT_EQ(result.exported, 1U);
    EXPECT_EQ(readAll(root / "out" / "a.bin"), contents[i]);
  }
}

TEST(EmbeddedFileToolsNew, CanExportNeedsASafeNameAndAVersionWithItsHead) {
  FileVersion whole;
  whole.status = FileStatus::kOk;
  FileVersion headless;
  headless.status = FileStatus::kError;
  EXPECT_TRUE(canExport("@SYS/a.txt", &whole));
  EXPECT_FALSE(canExport("../a.txt", &whole));
  EXPECT_FALSE(canExport("@SYS/a.txt", &headless));
  EXPECT_FALSE(canExport("@SYS/a.txt", nullptr));
}

TEST(EmbeddedFileToolsNew, DefaultVersionPrefersAHeadThenTheMostDataThenTheLatest) {
  const auto version = [](uint32_t start, uint8_t size) {
    FileVersion v;
    v.status = start == 0 ? FileStatus::kOk : FileStatus::kError;
    v.next_offset = uint64_t{start} + size;
    v.chunks = {{0, size}};
    return v;
  };
  const auto selected = [](const std::vector<FileVersion>& versions) {
    const EmbeddedFile file{"a.bin", versions};
    return defaultVersion(file) - file.versions.data();
  };
  EXPECT_EQ(defaultVersion(EmbeddedFile{}), nullptr);
  EXPECT_EQ(selected({version(0, 1), version(0, 3), version(0, 2)}), 1);
  EXPECT_EQ(selected({version(0, 3), version(0, 3)}), 1);
  EXPECT_EQ(selected({version(0, 1), version(8, 9)}), 0);
  EXPECT_EQ(selected({version(8, 9), version(0, 1)}), 1);
  EXPECT_EQ(selected({version(8, 4), version(100, 1)}), 0);  // the second ends further out, but holds less data
}

TEST(EmbeddedFileToolsNew, ScannedNamesEscapeNonPrintableBytesAndPercent) {
  const auto files =
      scanFiles(buildLog({{"@SYS/crash.bin", "a"}, {"tab\there\x7F", "b"}, {"a%FF", "c"}, {"a\xFF", "d"}}));
  std::vector<std::string> names;
  for (const auto& f : files) {
    names.push_back(f.name);
  }
  // '%' is escaped too, so an escape sequence in the log cannot be confused with a sanitized byte.
  EXPECT_EQ(names, (std::vector<std::string>{"@SYS/crash.bin", "a%25FF", "a%FF", "tab%09here%7F"}));
}

TEST_F(ExportFixtureNew, ScannedNamesAreSanitizedAndExportedUnderTheSanitizedName) {
  const auto files = scan({{"bad\xFF.bin", "x"}, {"50%.bin", "y"}});
  ASSERT_EQ(files.size(), 2U);
  EXPECT_EQ(files[0].name, "50%.bin");
  EXPECT_EQ(files[1].name, "bad%FF.bin");
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 2U);
  EXPECT_TRUE(result.failed.empty());
  EXPECT_EQ(readAll(root / "out" / "50%.bin"), "y");
  EXPECT_EQ(readAll(root / "out" / "bad%FF.bin"), "x");
}

TEST(EmbeddedFileToolsNew, ScannedNamesKeepValidUtf8AndEscapeTheRest) {
  const std::vector<std::pair<std::string, std::string>> cases = {
      {"\xE4\xB8\xAD\xE6\x96\x87.lua", "\xE4\xB8\xAD\xE6\x96\x87.lua"},  // two Chinese characters
      {"\xF0\x9F\x9A\x81", "\xF0\x9F\x9A\x81"},
      {"cut\xE4\xB8", "cut%E4%B8"},            // truncated by the 16-byte field
      {"o\xC0\xAF", "o%C0%AF"},                // overlong
      {"s\xED\xA0\x80", "s%ED%A0%80"},         // surrogate
      {"h\xF4\x90\x80\x80", "h%F4%90%80%80"},  // above U+10FFFF
      {"c\xC2\x85", "c%C2%85"},                // C1 control
  };
  for (const auto& [raw, expected] : cases) {
    const auto files = scanFiles(buildLog({{raw, "x"}}));
    ASSERT_EQ(files.size(), 1U);
    EXPECT_EQ(files[0].name, expected);
  }
}

TEST_F(ExportFixtureNew, AUtf8NameIsWrittenUnderThatName) {
  const auto files = scan({{"\xE4\xB8\xAD.lua", "x"}});
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  EXPECT_EQ(readAll(root / "out" / fs::path(L"\u4E2D.lua")), "x");
}

// Whether U+00C9 and U+00E9 name one file is up to the file system: either both exist or one is reported.
TEST_F(ExportFixtureNew, NamesTheFileSystemFoldsNeverOverwriteEachOtherSilently) {
  const auto files = scan({{"\xC3\x89.bin", "upper"}, {"\xC3\xA9.bin", "lower"}});
  ASSERT_EQ(files.size(), 2U);
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  const auto on_disk = std::distance(fs::directory_iterator(root / "out"), fs::directory_iterator());
  EXPECT_EQ(result.exported, static_cast<size_t>(on_disk));
  EXPECT_EQ(result.exported + result.failed.size(), 2U);
}

TEST_F(ExportFixtureNew, ChangedContentUnderAnUnprintableNameIsRefused) {
  const auto files = scan({{"a\xFF.bin", "first"}});
  writeBytes(log_path, buildLog({{"a\xFF.bin", "other"}}));
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 0U);
  EXPECT_EQ(result.failed.size(), 1U);
}

TEST_F(ExportFixtureNew, FilesWithTheSameTargetPathAreReportedNotOverwritten) {
  // Both separators split path components, so these two different names resolve to one target.
  const auto files = scan({{"dir/x.bin", "one"}, {"dir\\x.bin", "two"}, {"ok.bin", "fine"}});
  ASSERT_EQ(files.size(), 3U);
  const auto result = exportEmbeddedFiles(log_path, defaultItems(files), root / "out", OverwritePolicy::kOverwrite);
  EXPECT_EQ(result.exported, 1U);
  EXPECT_EQ(result.failed.size(), 2U);
  EXPECT_FALSE(fs::exists(root / "out" / "dir" / "x.bin"));
  EXPECT_EQ(readAll(root / "out" / "ok.bin"), "fine");
}
