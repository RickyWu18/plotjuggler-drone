// SPDX-License-Identifier: MIT

#include "pj_drone_core/io/exclusive_file.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>

namespace fs = std::filesystem;
namespace io = pj_drone::io;

namespace {

std::string readAll(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

class ExclusiveFile : public ::testing::Test {
 protected:
  void SetUp() override {
    root = fs::temp_directory_path() / "pj_drone_exclusive_file_test";
    fs::remove_all(root);
    fs::create_directories(root);
  }
  void TearDown() override {
    std::error_code ec;
    fs::remove_all(root, ec);
  }

  fs::path root;
};

}  // namespace

TEST_F(ExclusiveFile, ANewFileIsWrittenWithoutNewlineTranslation) {
  std::FILE* file = io::createExclusive(root / "new.bin");
  ASSERT_NE(file, nullptr);
  EXPECT_EQ(std::fwrite("a\nb", 1, 3, file), 3U);
  EXPECT_EQ(std::fclose(file), 0);
  EXPECT_EQ(readAll(root / "new.bin"), "a\nb");
}

TEST_F(ExclusiveFile, AnExistingFileIsRefusedAndKeepsItsContent) {
  std::ofstream(root / "mine.bin") << "mine";
  std::FILE* file = io::createExclusive(root / "mine.bin");
  EXPECT_EQ(file, nullptr);
  if (file != nullptr) {
    std::fclose(file);
  }
  EXPECT_EQ(readAll(root / "mine.bin"), "mine");
}

TEST_F(ExclusiveFile, ADanglingSymlinkIsRefusedAndItsTargetIsNotCreated) {
  std::error_code ec;
  fs::create_symlink(root / "target.bin", root / "link.bin", ec);
  if (ec) {
    GTEST_SKIP() << "cannot create symbolic links (Windows needs Developer Mode or an elevated shell): "
                 << ec.message();
  }
  std::FILE* file = io::createExclusive(root / "link.bin");
  EXPECT_EQ(file, nullptr);
  if (file != nullptr) {
    std::fclose(file);
  }
  EXPECT_FALSE(fs::exists(root / "target.bin"));
  EXPECT_TRUE(fs::is_symlink(root / "link.bin"));
}
