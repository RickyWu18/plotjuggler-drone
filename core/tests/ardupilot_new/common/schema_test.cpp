// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/schema.hpp"

#include <gtest/gtest.h>

#include "../bin_builder.hpp"

using namespace pj_drone::ardupilot_new;
namespace bb = bin_builder_new;

namespace {

// The payload of a FMT row, as schemaFromFmt() takes it (the 3-byte header is not part of it).
MessageSchema schemaOf(uint8_t type, uint8_t length, const char* name, const char* format, const char* labels) {
  bb::Bytes row;
  bb::fmt(row, type, length, name, format, labels);
  return schemaFromFmt(row.data() + 3);
}

}  // namespace

TEST(Format, ByteFormats) {
  EXPECT_TRUE(formatIsByte('B'));
  EXPECT_TRUE(formatIsByte('M'));
  EXPECT_TRUE(formatIsByte('b'));
  EXPECT_FALSE(formatIsByte('H'));
  EXPECT_TRUE(formatIsUnsignedByte('B'));
  EXPECT_TRUE(formatIsUnsignedByte('M'));
  EXPECT_FALSE(formatIsUnsignedByte('b'));
}

TEST(Format, SizesAndTypes) {
  EXPECT_EQ(formatByteSize('Q'), 8u);
  EXPECT_EQ(formatByteSize('Z'), 64u);
  EXPECT_EQ(formatByteSize('?'), 0u);
  EXPECT_EQ(formatNativeType('L'), ValueType::kInt32);
  EXPECT_EQ(formatNativeType('N'), ValueType::kString);
  EXPECT_TRUE(formatIsString('n'));
  EXPECT_TRUE(formatIsArray('a'));
}

TEST(Format, ImplicitScales) {
  EXPECT_DOUBLE_EQ(formatImplicitScale('c'), 1e-2);
  EXPECT_DOUBLE_EQ(formatImplicitScale('E'), 1e-4);
  EXPECT_DOUBLE_EQ(formatImplicitScale('L'), 1e-7);
  EXPECT_DOUBLE_EQ(formatImplicitScale('f'), 1.0);
}

TEST(FieldSchema, SetScaleKeepsTheTypeConsistent) {
  FieldSchema number;
  number.fmt = 'H';
  number.setScale(1.0);
  EXPECT_EQ(number.type, ValueType::kUint16);
  number.setScale(0.5);
  EXPECT_EQ(number.type, ValueType::kFloat64);

  FieldSchema text;
  text.fmt = 'N';
  text.setScale(0.5);
  EXPECT_EQ(text.type, ValueType::kString);
}

TEST(SchemaFromFmt, ReadsFieldsOffsetsAndTheTimeColumn) {
  const MessageSchema s = schemaOf(7, 3 + 8 + 4 + 16, "ABCD", "QfN", "TimeUS,X,Name");
  EXPECT_EQ(s.id, 7);
  EXPECT_EQ(s.name, "ABCD");
  EXPECT_EQ(s.payload_size, 28);
  EXPECT_EQ(s.time_field, 0);
  ASSERT_EQ(s.fields.size(), 3u);
  EXPECT_EQ(s.fields[1].offset, 8);
  EXPECT_EQ(s.fields[2].offset, 12);
  EXPECT_EQ(s.fields[2].name, "Name");
}

TEST(SchemaFromFmt, ATimeColumnMustBeAQ) {
  EXPECT_EQ(schemaOf(7, 3 + 4, "ABCD", "I", "TimeUS").time_field, -1);
}

TEST(MessageSchema, FindFieldByNameFormatAndType) {
  const MessageSchema s = schemaOf(7, 3 + 8 + 1 + 4, "ABCD", "QBI", "TimeUS,Id,Ms");
  EXPECT_EQ(s.findField("Id"), 1);
  EXPECT_EQ(s.findField("Nope"), -1);
  EXPECT_EQ(s.findField("Id", formatIsUnsignedByte), 1);
  EXPECT_EQ(s.findField("Ms", formatIsByte), -1);
  EXPECT_EQ(s.findField("Ms", ValueType::kUint32), 2);
  EXPECT_EQ(s.findField("Ms", ValueType::kUint16), -1);
}

TEST(MessageSchema, SameDefinitionComparesLengthNameAndFields) {
  const MessageSchema a = schemaOf(7, 16, "ABCD", "QBf", "TimeUS,I,X");
  EXPECT_TRUE(a.sameDefinition(schemaOf(7, 16, "ABCD", "QBf", "TimeUS,I,X")));
  EXPECT_FALSE(a.sameDefinition(schemaOf(7, 16, "ABCD", "QBf", "TimeUS,I,Y")));
  EXPECT_FALSE(a.sameDefinition(schemaOf(7, 16, "ABCD", "QBd", "TimeUS,I,X")));
  EXPECT_FALSE(a.sameDefinition(schemaOf(7, 17, "ABCD", "QBf", "TimeUS,I,X")));
}

TEST(MessageSchema, InstanceColumnByUnitOrLabel) {
  MessageSchema by_unit = schemaOf(7, 16, "ABCD", "QBf", "TimeUS,Sensor,X");
  by_unit.chooseInstanceField();
  EXPECT_EQ(by_unit.instance_field, -1);
  by_unit.fields[1].unit_id = '#';
  by_unit.chooseInstanceField();
  EXPECT_EQ(by_unit.instance_field, 1);

  MessageSchema by_label = schemaOf(7, 16, "ABCD", "QBf", "TimeUS,Instance,X");
  by_label.chooseInstanceField();
  EXPECT_EQ(by_label.instance_field, 1);
}

TEST(MessageSchema, InstanceColumnMustBeAnUnsignedByte) {
  MessageSchema s = schemaOf(7, 17, "ABCD", "QHf", "TimeUS,I,X");
  s.chooseInstanceField();
  EXPECT_EQ(s.instance_field, -1);
}
