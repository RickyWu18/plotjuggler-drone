// SPDX-License-Identifier: MIT

#include "../arrow_batch.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace ap = pj_drone::ardupilot;
using ardupilot_detail::ArrowBatch;
using ardupilot_detail::BatchColumn;

constexpr size_t kRows = 16;

std::vector<BatchColumn> mixedColumns() {
  return {
      {"Roll", ap::ValueType::kFloat32},
      {"Count", ap::ValueType::kUint8},
      {"Name", ap::ValueType::kString},
  };
}

template <class T>
T valueAt(const void* buffer, int64_t index) {
  T value;
  std::memcpy(&value, static_cast<const uint8_t*>(buffer) + static_cast<size_t>(index) * sizeof(T), sizeof(T));
  return value;
}

PJ::sdk::ArrowStreamHolder take(ArrowBatch& batch) {
  PJ::sdk::ArrowStreamHolder stream = batch.takeStream();
  EXPECT_TRUE(stream.valid());
  return stream;
}

PJ::sdk::ArrowArrayHolder nextArray(PJ::sdk::ArrowStreamHolder& stream) {
  PJ::sdk::ArrowArrayHolder array;
  EXPECT_EQ(stream.get()->get_next(stream.get(), array.out()), 0);
  return array;
}

TEST(ArrowBatchTest, StreamCarriesATimestampColumnThenOneColumnPerField) {
  ArrowBatch batch(mixedColumns(), kRows);
  const std::vector<size_t> source = {0, 1, 2};
  const std::vector<ap::SampleValue> row1 = {1.5f, uint8_t{7}, std::string_view("AB")};
  const std::vector<ap::SampleValue> row2 = {2.5f, uint8_t{9}, std::string_view("")};
  const std::vector<ap::SampleValue> row3 = {3.5f, uint8_t{11}, std::string_view("CDE")};
  EXPECT_FALSE(batch.addRow(100, row1.data(), source));
  EXPECT_FALSE(batch.addRow(200, row2.data(), source));
  EXPECT_FALSE(batch.addRow(300, row3.data(), source));

  PJ::sdk::ArrowStreamHolder stream = take(batch);
  ASSERT_TRUE(stream.valid());

  PJ::sdk::ArrowSchemaHolder schema;
  ASSERT_EQ(stream.get()->get_schema(stream.get(), schema.out()), 0);
  ASSERT_EQ(schema.get()->n_children, 4);
  EXPECT_STREQ(schema.get()->format, "+s");
  const char* const names[] = {ArrowBatch::kTimestampColumn, "Roll", "Count", "Name"};
  const char* const formats[] = {"l", "f", "C", "u"};
  for (int i = 0; i < 4; ++i) {
    EXPECT_STREQ(schema.get()->children[i]->name, names[i]);
    EXPECT_STREQ(schema.get()->children[i]->format, formats[i]);
  }

  PJ::sdk::ArrowArrayHolder array = nextArray(stream);
  ASSERT_TRUE(array.valid());
  const ArrowArray* root = array.get();
  ASSERT_EQ(root->length, 3);
  ASSERT_EQ(root->n_children, 4);
  EXPECT_EQ(root->null_count, 0);

  EXPECT_EQ(valueAt<int64_t>(root->children[0]->buffers[1], 0), 100);
  EXPECT_EQ(valueAt<int64_t>(root->children[0]->buffers[1], 2), 300);
  EXPECT_FLOAT_EQ(valueAt<float>(root->children[1]->buffers[1], 1), 2.5f);
  EXPECT_EQ(valueAt<uint8_t>(root->children[2]->buffers[1], 2), 11);

  const ArrowArray* names_column = root->children[3];
  ASSERT_EQ(names_column->n_buffers, 3);
  EXPECT_EQ(valueAt<int32_t>(names_column->buffers[1], 0), 0);
  EXPECT_EQ(valueAt<int32_t>(names_column->buffers[1], 1), 2);
  EXPECT_EQ(valueAt<int32_t>(names_column->buffers[1], 2), 2) << "an empty string repeats the offset";
  EXPECT_EQ(valueAt<int32_t>(names_column->buffers[1], 3), 5);
  EXPECT_EQ(std::string(static_cast<const char*>(names_column->buffers[2]), 5), "ABCDE");

  PJ::sdk::ArrowArrayHolder end = nextArray(stream);
  EXPECT_FALSE(end.valid()) << "the stream ends after its one batch";
}

TEST(ArrowBatchTest, AddRowSaysWhenTheBatchIsFull) {
  ArrowBatch batch({{"V", ap::ValueType::kFloat64}}, 2);
  const std::vector<size_t> source = {0};
  const std::vector<ap::SampleValue> row = {1.0};

  EXPECT_TRUE(batch.empty());
  EXPECT_FALSE(batch.addRow(1, row.data(), source));
  EXPECT_FALSE(batch.empty());
  EXPECT_TRUE(batch.addRow(2, row.data(), source));

  PJ::sdk::ArrowStreamHolder stream = take(batch);
  EXPECT_EQ(nextArray(stream).get()->length, 2);
}

TEST(ArrowBatchTest, TakingAStreamEmptiesTheBatchAndTheStreamKeepsItsRows) {
  ArrowBatch batch({{"V", ap::ValueType::kFloat64}}, kRows);
  const std::vector<size_t> source = {0};
  const std::vector<ap::SampleValue> first = {1.0};
  const std::vector<ap::SampleValue> second = {2.0};
  EXPECT_FALSE(batch.addRow(1, first.data(), source));
  PJ::sdk::ArrowStreamHolder taken = take(batch);
  EXPECT_TRUE(batch.empty());
  EXPECT_FALSE(batch.addRow(2, second.data(), source));

  PJ::sdk::ArrowArrayHolder array = nextArray(taken);
  ASSERT_EQ(array.get()->length, 1);
  EXPECT_EQ(valueAt<int64_t>(array.get()->children[0]->buffers[1], 0), 1);
  EXPECT_DOUBLE_EQ(valueAt<double>(array.get()->children[1]->buffers[1], 0), 1.0);
  EXPECT_FALSE(batch.empty()) << "rows added after the take belong to the next stream";

  PJ::sdk::ArrowStreamHolder next = take(batch);
  EXPECT_DOUBLE_EQ(valueAt<double>(nextArray(next).get()->children[1]->buffers[1], 0), 2.0);
}

TEST(ArrowBatchTest, SchemaCanBeReadMoreThanOnce) {
  ArrowBatch batch(mixedColumns(), kRows);
  const std::vector<size_t> source = {0, 1, 2};
  const std::vector<ap::SampleValue> row = {1.f, uint8_t{1}, std::string_view("x")};
  EXPECT_FALSE(batch.addRow(1, row.data(), source));
  PJ::sdk::ArrowStreamHolder stream = take(batch);

  for (int i = 0; i < 3; ++i) {
    PJ::sdk::ArrowSchemaHolder schema;
    ASSERT_EQ(stream.get()->get_schema(stream.get(), schema.out()), 0);
    EXPECT_EQ(schema.get()->n_children, 4);
  }
}

TEST(ArrowBatchTest, ValuesAreConvertedToTheColumnType) {
  ArrowBatch batch(
      {{"F", ap::ValueType::kFloat32}, {"N", ap::ValueType::kInt16}, {"S", ap::ValueType::kString}}, kRows);
  const std::vector<size_t> source = {0, 1, 2};
  // A double into a float column, a string into a number column, a number into a string column.
  const std::vector<ap::SampleValue> row = {2.25, std::string_view("oops"), 42};
  EXPECT_FALSE(batch.addRow(5, row.data(), source));
  PJ::sdk::ArrowStreamHolder stream = take(batch);

  PJ::sdk::ArrowArrayHolder array = nextArray(stream);
  const ArrowArray* root = array.get();
  EXPECT_FLOAT_EQ(valueAt<float>(root->children[1]->buffers[1], 0), 2.25f);
  EXPECT_EQ(valueAt<int16_t>(root->children[2]->buffers[1], 0), 0);
  EXPECT_EQ(valueAt<int32_t>(root->children[3]->buffers[1], 1), 0) << "no text: an empty string";
}

TEST(ArrowBatchTest, AValueOutsideTheColumnTypeWrapsLikeACast) {
  ArrowBatch batch({{"B", ap::ValueType::kInt8}, {"U", ap::ValueType::kUint64}}, kRows);
  const std::vector<size_t> source = {0, 1};
  const std::vector<ap::SampleValue> row = {int32_t{300}, uint64_t{UINT64_MAX}};
  EXPECT_FALSE(batch.addRow(1, row.data(), source)) << "not refused as out of range";
  PJ::sdk::ArrowStreamHolder stream = take(batch);

  PJ::sdk::ArrowArrayHolder array = nextArray(stream);
  EXPECT_EQ(valueAt<int8_t>(array.get()->children[1]->buffers[1], 0), static_cast<int8_t>(300));
  EXPECT_EQ(valueAt<uint64_t>(array.get()->children[2]->buffers[1], 0), UINT64_MAX);
}

TEST(ArrowBatchTest, ColumnsReadTheirSourceValueByIndex) {
  // The sink drops fields the host refused, so column i may read a later value.
  ArrowBatch batch({{"B", ap::ValueType::kUint8}, {"D", ap::ValueType::kUint8}}, kRows);
  const std::vector<size_t> source = {1, 3};
  const std::vector<ap::SampleValue> row = {uint8_t{10}, uint8_t{11}, uint8_t{12}, uint8_t{13}};
  EXPECT_FALSE(batch.addRow(1, row.data(), source));
  PJ::sdk::ArrowStreamHolder stream = take(batch);

  PJ::sdk::ArrowArrayHolder array = nextArray(stream);
  EXPECT_EQ(valueAt<uint8_t>(array.get()->children[1]->buffers[1], 0), 11);
  EXPECT_EQ(valueAt<uint8_t>(array.get()->children[2]->buffers[1], 0), 13);
}

TEST(ArrowBatchTest, AnArrayOutlivesTheStreamThatMadeIt) {
  ArrowBatch batch({{"V", ap::ValueType::kInt32}}, kRows);
  const std::vector<size_t> source = {0};
  const std::vector<ap::SampleValue> row = {int32_t{77}};
  EXPECT_FALSE(batch.addRow(9, row.data(), source));

  PJ::sdk::ArrowArrayHolder array;
  {
    PJ::sdk::ArrowStreamHolder stream = take(batch);
    array = nextArray(stream);
  }
  EXPECT_EQ(valueAt<int32_t>(array.get()->children[1]->buffers[1], 0), 77);
}

}  // namespace
