// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/tools/parameter_tools.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace pj_drone::ardupilot_new;

TEST(ParameterToolsNew, FormatsValuesLikeTheOriginalPlugin) {
  EXPECT_EQ(formatParamValue(0.5), "0.5");
  EXPECT_EQ(formatParamValue(1234567.891), "1234567.9");
}

TEST(ParameterToolsNew, ParamFilterIsCaseInsensitiveRegexWithSubstringFallback) {
  EXPECT_TRUE(ParamFilter("").matches("ATC_RAT_P"));
  EXPECT_TRUE(ParamFilter("^atc").matches("ATC_RAT_P"));
  EXPECT_FALSE(ParamFilter("^RAT").matches("ATC_RAT_P"));
  EXPECT_TRUE(ParamFilter("RAT_.*P").matches("ATC_RAT_P"));
  // "(" is not a valid regex: falls back to a plain substring match.
  EXPECT_TRUE(ParamFilter("(").matches("A(B"));
  EXPECT_FALSE(ParamFilter("(").matches("AB"));
}

TEST(ParameterToolsNew, FilterSortsByNameAndBuildsParamFile) {
  const std::vector<Parameter> params = {{"B_PARAM", 2.0}, {"A_PARAM", 0.25}, {"C_OTHER", 3.0}};
  const auto filtered = filterParameters(params, "PARAM");
  ASSERT_EQ(filtered.size(), 2U);
  EXPECT_EQ(filtered[0].name, "A_PARAM");

  const auto path = std::filesystem::temp_directory_path() / "pj_drone_parameter_tools_test.param";
  ASSERT_TRUE(writeParamFile(path, filtered));
  std::ifstream in(path, std::ios::binary);
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  in.close();
  std::filesystem::remove(path);
  EXPECT_EQ(text, "A_PARAM,0.25\nB_PARAM,2\n");
}
