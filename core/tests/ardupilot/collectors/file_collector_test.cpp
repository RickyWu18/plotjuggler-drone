// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include "../bin_builder.hpp"
#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"
#include "pj_drone_core/util/sha256.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kFile = 44;
constexpr uint32_t kSizeLimit = 256u * 1024 * 1024;

bb::Bytes fileFormat() {
  bb::Bytes log;
  bb::fmt(log, kFile, 3 + 8 + 16 + 4 + 1 + 64, "FILE", "QNIBZ", "TimeUS,FileName,Offset,Length,Data");
  return log;
}

void chunk(bb::Bytes& log, const std::string& name, uint32_t offset, const std::string& data, uint8_t declared) {
  bb::header(log, kFile);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, name, 16);
  bb::put<uint32_t>(log, offset);
  bb::put<uint8_t>(log, declared);
  bb::putStr(log, data, 64);
}

void chunk(bb::Bytes& log, const std::string& name, uint32_t offset, const std::string& data) {
  chunk(log, name, offset, data, static_cast<uint8_t>(data.size()));
}

std::vector<EmbeddedFile> collect(const bb::Bytes& log) {
  FileCollector files;
  walk({log.data(), log.size()}, {&files});
  return files.take();
}

std::string content(const EmbeddedFile& file, const bb::Bytes& log) {
  std::string out;
  EXPECT_TRUE(streamEmbeddedFile(file, log.data(), log.size(), [&](const uint8_t* p, size_t n) {
    out.append(reinterpret_cast<const char*>(p), n);
    return true;
  }));
  return out;
}

}  // namespace

TEST(FileCollector, ALaterChunkReplacesTheMiddleOfAnEarlierOne) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.txt", 0, "abcdefgh");
  chunk(log, "a.txt", 3, "XY");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(content(files[0], log), "abcXYfgh");
  EXPECT_EQ(files[0].size, 8u);
  EXPECT_EQ(files[0].covered_bytes, 8u);
  EXPECT_EQ(files[0].gap_bytes, 0u);
  EXPECT_EQ(files[0].overlap_bytes, 2u);
}

TEST(FileCollector, ALaterChunkOverTheHeadOfAnEarlierOneKeepsItsTail) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.txt", 2, "abcd");
  chunk(log, "a.txt", 0, "XYZ");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(content(files[0], log), "XYZbcd");
  EXPECT_EQ(files[0].overlap_bytes, 1u);
}

TEST(FileCollector, AChunkAcrossSeveralRunsAndTheGapBetweenThemReplacesThemAll) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.txt", 0, "aa");
  chunk(log, "a.txt", 3, "bb");  // byte 2 is a gap until the next chunk
  chunk(log, "a.txt", 1, "XXXXXX");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(content(files[0], log), "aXXXXXX");
  EXPECT_EQ(files[0].gap_bytes, 0u);
  EXPECT_EQ(files[0].overlap_bytes, 3u);
}

TEST(FileCollector, TheSameChunkTwiceCountsAsOverlapNotAsMoreContent) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.txt", 0, "abc");
  chunk(log, "a.txt", 0, "abc");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(content(files[0], log), "abc");
  EXPECT_EQ(files[0].size, 3u);
  EXPECT_EQ(files[0].overlap_bytes, 3u);
}

TEST(FileCollector, ALengthBeyondTheDataFieldStoresTheFieldAndEstimatesTheDeclaredSize) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.txt", 0, std::string(64, 'x'), 200);
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  ASSERT_EQ(files[0].chunks.size(), 1u);
  EXPECT_EQ(files[0].chunks[0].declared_length, 200);
  EXPECT_EQ(files[0].chunks[0].length, 64);
  EXPECT_EQ(files[0].size, 64u);
  EXPECT_EQ(files[0].estimated_size, 200u);
}

TEST(FileCollector, RowsWithoutANameOrWithoutBytesAreIgnored) {
  bb::Bytes log = fileFormat();
  chunk(log, "", 0, "abc");
  chunk(log, "a.txt", 0, "abc", 0);
  EXPECT_TRUE(collect(log).empty());
}

TEST(FileCollector, AFileLargerThanTheLimitIsLeftOut) {
  bb::Bytes log = fileFormat();
  chunk(log, "at_limit.bin", kSizeLimit - 1, "x");
  chunk(log, "over_limit.bin", kSizeLimit, "x");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(files[0].name, "at_limit.bin");
  EXPECT_EQ(files[0].size, kSizeLimit);
  EXPECT_EQ(files[0].gap_bytes, kSizeLimit - 1u);
}

TEST(FileCollector, TheDigestIsTakenOverTheNameAndEveryFileRecord) {
  bb::Bytes log = fileFormat();
  chunk(log, "a.bin", 0, "abc");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 1u);
  // Name length (LE64) and name, chunk count (LE64), then per chunk: offset (LE32), Length, stored length, data.
  pj_drone::util::Sha256 expected;
  const uint8_t head[] = {5, 0, 0, 0, 0, 0, 0, 0, 'a', '.', 'b', 'i', 'n', 1, 0, 0, 0, 0, 0, 0, 0};
  const uint8_t chunk_fixed[] = {0, 0, 0, 0, 3, 3};
  expected.update(head, sizeof(head));
  expected.update(chunk_fixed, sizeof(chunk_fixed));
  expected.update(reinterpret_cast<const uint8_t*>("abc"), 3);
  EXPECT_EQ(files[0].sha256, expected.hexDigest());
}

TEST(FileCollector, TheDigestChangesWithEveryRecordEvenOneLaterChunksHide) {
  const auto digest_of = [](const std::vector<std::pair<uint32_t, std::string>>& chunks) {
    bb::Bytes log = fileFormat();
    for (const auto& [offset, data] : chunks) {
      chunk(log, "a.bin", offset, data);
    }
    return collect(log).at(0).sha256;
  };
  const std::string base = digest_of({{0, "AAAA"}, {0, "BBBB"}});
  EXPECT_EQ(base, digest_of({{0, "AAAA"}, {0, "BBBB"}}));
  EXPECT_NE(base, digest_of({{0, "XXXX"}, {0, "BBBB"}}));  // the hidden chunk changed, the content did not
  EXPECT_NE(base, digest_of({{0, "BBBB"}, {0, "AAAA"}}));  // the order changed
  EXPECT_NE(digest_of({{0, "ab"}, {2, "cd"}}), digest_of({{0, "abcd"}}));  // the same content, split differently
}

TEST(FileCollector, FilesAreListedByName) {
  bb::Bytes log = fileFormat();
  chunk(log, "c.txt", 0, "c");
  chunk(log, "a.txt", 0, "a");
  chunk(log, "b.txt", 0, "b");
  const std::vector<EmbeddedFile> files = collect(log);
  ASSERT_EQ(files.size(), 3u);
  EXPECT_EQ(files[0].name, "a.txt");
  EXPECT_EQ(files[1].name, "b.txt");
  EXPECT_EQ(files[2].name, "c.txt");
}
