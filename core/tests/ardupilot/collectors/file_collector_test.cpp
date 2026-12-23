// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "../bin_builder.hpp"
#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

bb::Bytes fileFormat() {
  bb::Bytes log;
  bb::fileFormat(log);
  return log;
}

std::vector<EmbeddedFile> collect(const bb::Bytes& log) {
  FileCollector files;
  walk({log.data(), log.size()}, {&files});
  return files.take();
}

std::string content(const FileVersion* version, const bb::Bytes& log) {
  std::string out;
  EXPECT_NE(version, nullptr);
  if (version != nullptr) {
    for (const FileChunk& c : version->chunks) {
      out.append(reinterpret_cast<const char*>(log.data()) + c.log_pos, c.length);
    }
  }
  return out;
}

std::string selectedContent(const EmbeddedFile& file, const bb::Bytes& log) {
  return content(&file.versions.at(defaultVersion(file).value()), log);
}

}  // namespace

TEST(FileCollector, AChunkThatContinuesIsAppendedEvenAfterAShortOne) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, std::string(64, 'x'));
  bb::fileChunk(log, "a.txt", 64, "abc");
  bb::fileChunk(log, "a.txt", 67, "def");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  ASSERT_EQ(files[0].versions.size(), 1u);
  EXPECT_TRUE(files[0].versions[0].hasHead());
  EXPECT_EQ(content(&files[0].versions[0], log), std::string(64, 'x') + "abcdef");
}

TEST(FileCollector, VersionsWithDifferentContentAreKeptInLogOrder) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "AAAA");
  bb::fileChunk(log, "a.txt", 4, "AAAA");
  bb::fileChunk(log, "a.txt", 0, "BBBB");
  bb::fileChunk(log, "a.txt", 20, "tail");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  const std::vector<FileVersion>& versions = files[0].versions;
  ASSERT_EQ(versions.size(), 3u);
  EXPECT_EQ(content(&versions[0], log), "AAAAAAAA");
  EXPECT_EQ(content(&versions[1], log), "BBBB");
  EXPECT_FALSE(versions[2].hasHead());
  EXPECT_EQ(versions[2].start_offset, 20u);
  EXPECT_EQ(versions[2].size, 4u);
  EXPECT_EQ(versions[2].endOffset(), 24u);
}

TEST(FileCollector, OnlyTheLatestOfTheVersionsWithTheSameContentIsKept) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "same");
  bb::fileChunk(log, "a.txt", 0, "x");
  bb::fileChunk(log, "a.txt", 0, "same");
  bb::fileChunk(log, "a.txt", 0, "y");
  const size_t before_other_file = log.size();
  bb::fileChunk(log, "b.txt", 0, "same");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 2u);
  const std::vector<FileVersion>& versions = files[0].versions;
  ASSERT_EQ(versions.size(), 3u);
  EXPECT_EQ(content(&versions[0], log), "x");
  EXPECT_EQ(content(&versions[1], log), "same");
  EXPECT_EQ(content(&versions[2], log), "y");
  ASSERT_EQ(files[1].versions.size(), 1u);
  EXPECT_GT(files[1].versions[0].chunks.at(0).log_pos, before_other_file);
}

TEST(FileCollector, AVersionWithoutItsHeadNeverReplacesOneWithTheSameContent) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "same");
  bb::fileChunk(log, "a.txt", 64, "same");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  ASSERT_EQ(files[0].versions.size(), 2u);
  EXPECT_TRUE(files[0].versions[0].hasHead());
}

TEST(FileCollector, AJumpInOffsetKeepsThePartBeforeIt) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "abc");
  bb::fileChunk(log, "a.txt", 10, "a longer tail");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(files[0].versions.size(), 2u);
  EXPECT_EQ(selectedContent(files[0], log), "abc");
}

TEST(FileCollector, ARewriteThatLostItsHeadLeavesTheEarlierVersionIntact) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "AAAA");
  bb::fileChunk(log, "a.txt", 4, "AAAA");
  bb::fileChunk(log, "a.txt", 4, "BBBB");
  bb::fileChunk(log, "a.txt", 8, "BBBBBBBB");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(files[0].versions.size(), 2u);
  EXPECT_EQ(selectedContent(files[0], log), "AAAAAAAA");
}

TEST(FileCollector, InterleavedFilesAreTrackedSeparately) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "aa");
  bb::fileChunk(log, "b.txt", 0, "bbb");
  bb::fileChunk(log, "a.txt", 2, "AA");
  bb::fileChunk(log, "b.txt", 3, "BBB");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 2u);
  EXPECT_EQ(selectedContent(files[0], log), "aaAA");
  EXPECT_EQ(selectedContent(files[1], log), "bbbBBB");
}

TEST(FileCollector, ARecordWithAnUnusableLengthIsFilteredOut) {
  for (const uint8_t length : {uint8_t{0}, uint8_t{65}, uint8_t{255}}) {
    bb::Bytes log = fileFormat();
    bb::fileChunk(log, "a.txt", 0, "head");
    bb::fileChunk(log, "a.txt", 4, "lost", length);
    bb::fileChunk(log, "a.txt", 8, "tail");
    const std::vector<EmbeddedFile> files = collect(log);
    ASSERT_EQ(files.size(), 1u);
    EXPECT_EQ(files[0].versions.size(), 2u);
    EXPECT_EQ(selectedContent(files[0], log), "head");
  }
}

TEST(FileCollector, AFileWithOnlyUnusableRecordsIsListedWithoutAVersion) {
  for (const uint8_t length : {uint8_t{0}, uint8_t{200}}) {
    bb::Bytes log = fileFormat();
    bb::fileChunk(log, "a.txt", 0, "abc", length);
    const std::vector<EmbeddedFile> files = collect(log);
    ASSERT_EQ(files.size(), 1u);
    EXPECT_EQ(files[0].name, "a.txt");
    EXPECT_TRUE(files[0].versions.empty());
  }
}

TEST(FileCollector, BytesAfterLengthAreNotPartOfTheContent) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.txt", 0, "abcdef", 3);
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(selectedContent(files[0], log), "abc");
}

TEST(FileCollector, RowsWithoutANameAreIgnored) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "", 0, "abc");
  EXPECT_TRUE(collect(log).empty());
}

TEST(FileCollector, AnOffsetNearTheLimitDoesNotWrap) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "far.bin", 0xFFFFFFFFu, "x");
  bb::fileChunk(log, "far.bin", 0, "y");  // continues the first one only if the next offset wrapped to 0
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  ASSERT_EQ(files[0].versions.size(), 2u);
  EXPECT_EQ(files[0].versions[0].endOffset(), 0x100000000u);
}

TEST(FileCollector, TheDigestIsTheSha256OfTheContentHoweverItIsSplit) {
  constexpr const char* kSha256OfAbc = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "a.bin", 0, "abc");
  bb::fileChunk(log, "b.bin", 0, "a");
  bb::fileChunk(log, "b.bin", 1, "bc");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 2u);
  EXPECT_EQ(files[0].versions.at(0).sha256, kSha256OfAbc);
  EXPECT_EQ(files[1].versions.at(0).sha256, kSha256OfAbc);
}

TEST(FileCollector, FilesAreListedByName) {
  bb::Bytes log = fileFormat();
  bb::fileChunk(log, "c.txt", 0, "c");
  bb::fileChunk(log, "a.txt", 0, "a");
  bb::fileChunk(log, "b.txt", 0, "b");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 3u);
  EXPECT_EQ(files[0].name, "a.txt");
  EXPECT_EQ(files[1].name, "b.txt");
  EXPECT_EQ(files[2].name, "c.txt");
}
