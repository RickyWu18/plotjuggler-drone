// SPDX-License-Identifier: MIT

#include "pj_drone_core/util/utf8.hpp"

#include <gtest/gtest.h>

using pj_drone::util::escapeToUtf8;

TEST(EscapeToUtf8, ValidUtf8IsKept) {
  for (const char* text :
       {"", "@SYS/crash.bin", "\xE4\xB8\xAD\xE6\x96\x87.lua",  // two Chinese characters
        "\xF0\x9F\x9A\x81"}) {
    EXPECT_EQ(escapeToUtf8(text), text);
  }
}

TEST(EscapeToUtf8, InvalidBytesAreEscaped) {
  EXPECT_EQ(escapeToUtf8("a\xFF"), "a%FF");
  EXPECT_EQ(escapeToUtf8("cut\xE4\xB8"), "cut%E4%B8");            // truncated sequence
  EXPECT_EQ(escapeToUtf8("o\xC0\xAF"), "o%C0%AF");                // overlong
  EXPECT_EQ(escapeToUtf8("s\xED\xA0\x80"), "s%ED%A0%80");         // surrogate
  EXPECT_EQ(escapeToUtf8("h\xF4\x90\x80\x80"), "h%F4%90%80%80");  // above U+10FFFF
}

TEST(EscapeToUtf8, ControlCharactersAreEscaped) {
  EXPECT_EQ(escapeToUtf8("tab\there\x7F"), "tab%09here%7F");
  EXPECT_EQ(escapeToUtf8("c\xC2\x85"), "c%C2%85");  // C1
}

TEST(EscapeToUtf8, APercentIsEscapedOnlyWhenItReadsLikeAnEscape) {
  EXPECT_EQ(escapeToUtf8("50%.bin"), "50%.bin");
  EXPECT_EQ(escapeToUtf8("a%F"), "a%F");
  EXPECT_EQ(escapeToUtf8("a%FF"), "a%25FF");  // so it cannot be confused with an escaped 0xFF byte
}
