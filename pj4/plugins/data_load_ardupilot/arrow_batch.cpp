// SPDX-License-Identifier: MIT

#include "arrow_batch.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <pj_base/assert.hpp>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot;

namespace {

using WriteFn = void (*)(uint8_t* destination, const ap::SampleValue& value);

/// A string column has width 0 and no write function.
struct ColumnLayout {
  const char* format;
  size_t width;
  WriteFn write;
};

template <class T>
T numberAs(const ap::SampleValue& value) {
  return std::visit(
      [](auto v) -> T {
        if constexpr (std::is_same_v<decltype(v), std::string_view>) {
          return T{};
        } else {
          return static_cast<T>(v);
        }
      },
      value);
}

// Fast path: the value usually already has the column's type.
template <class T>
void writeNumber(uint8_t* destination, const ap::SampleValue& value) {
  const T* native = std::get_if<T>(&value);
  const T converted = native != nullptr ? *native : numberAs<T>(value);
  std::memcpy(destination, &converted, sizeof(T));
}

template <class T>
constexpr ColumnLayout fixedWidth(const char* format) {
  return {format, sizeof(T), &writeNumber<T>};
}

ColumnLayout columnLayout(ap::ValueType type) {
  switch (type) {
    case ap::ValueType::kInt8:
      return fixedWidth<int8_t>("c");
    case ap::ValueType::kUint8:
      return fixedWidth<uint8_t>("C");
    case ap::ValueType::kInt16:
      return fixedWidth<int16_t>("s");
    case ap::ValueType::kUint16:
      return fixedWidth<uint16_t>("S");
    case ap::ValueType::kInt32:
      return fixedWidth<int32_t>("i");
    case ap::ValueType::kUint32:
      return fixedWidth<uint32_t>("I");
    case ap::ValueType::kInt64:
      return fixedWidth<int64_t>("l");
    case ap::ValueType::kUint64:
      return fixedWidth<uint64_t>("L");
    case ap::ValueType::kFloat32:
      return fixedWidth<float>("f");
    case ap::ValueType::kFloat64:
      return fixedWidth<double>("g");
    case ap::ValueType::kString:
      return {"u", 0, nullptr};
  }
  return fixedWidth<double>("g");
}

}  // namespace

// Immutable once a stream owns it, so the array nodes can share it.
struct ArrowBatchData {
  struct Column {
    ColumnLayout layout{};
    bool is_string = false;
    std::unique_ptr<uint8_t[]> values;  // fixed-width columns: max_rows * width bytes
    std::vector<uint8_t> text;          // string columns: the bytes of every string
    std::vector<int32_t> offsets;       // string columns: rows + 1 entries
  };

  std::shared_ptr<const std::vector<BatchColumn>> names;  // columns[i] is named (*names)[i].name
  std::vector<int64_t> timestamps;
  std::vector<Column> columns;
};

namespace {

constexpr char kEmptyByte = 0;

std::unique_ptr<ArrowBatchData> makeData(const std::shared_ptr<const std::vector<BatchColumn>>& specs, size_t rows) {
  auto data = std::make_unique<ArrowBatchData>();
  data->names = specs;
  data->timestamps.reserve(rows);
  data->columns.reserve(specs->size());
  for (const BatchColumn& spec : *specs) {
    ArrowBatchData::Column column;
    column.layout = columnLayout(spec.type);
    column.is_string = spec.type == ap::ValueType::kString;
    if (column.is_string) {
      column.offsets.push_back(0);
    } else {
      column.values.reset(new uint8_t[rows * column.layout.width]);
    }
    data->columns.push_back(std::move(column));
  }
  return data;
}

const void* textBuffer(const ArrowBatchData::Column& column) {
  return column.text.empty() ? static_cast<const void*>(&kEmptyByte) : static_cast<const void*>(column.text.data());
}

// ---- release ------------------------------------------------------------------------------------------------------

// Release callback of a schema or array node: releases its children, then frees the Node it owns.
template <class Arrow, class Node>
void releaseNode(Arrow* arrow) {
  if (arrow == nullptr || arrow->release == nullptr) {
    return;
  }
  for (int64_t i = 0; i < arrow->n_children; ++i) {
    Arrow* child = arrow->children[i];
    if (child != nullptr && child->release != nullptr) {
      child->release(child);
    }
  }
  delete static_cast<Node*>(arrow->private_data);
  arrow->release = nullptr;
}

// ---- schema -------------------------------------------------------------------------------------------------------

struct SchemaNode {
  std::string name;
  std::string format;
  std::vector<std::unique_ptr<ArrowSchema>> kids;
  std::vector<ArrowSchema*> kid_ptrs;
};

ArrowSchema makeSchema(std::string name, std::string format, int64_t flags) {
  auto* node = new SchemaNode{std::move(name), std::move(format), {}, {}};
  ArrowSchema schema{};
  schema.format = node->format.c_str();
  schema.name = node->name.c_str();
  schema.flags = flags;
  schema.release = releaseNode<ArrowSchema, SchemaNode>;
  schema.private_data = node;
  return schema;
}

PJ::sdk::ArrowSchemaHolder buildSchema(const ArrowBatchData& data) {
  PJ::sdk::ArrowSchemaHolder root(makeSchema("", "+s", 0));
  auto* node = static_cast<SchemaNode*>(root.get()->private_data);
  auto add = [&](std::string name, const char* format) {
    node->kids.push_back(std::make_unique<ArrowSchema>(makeSchema(std::move(name), format, ARROW_FLAG_NULLABLE)));
    node->kid_ptrs.push_back(node->kids.back().get());
  };
  add(ArrowBatch::kTimestampColumn, "l");
  for (size_t i = 0; i < data.columns.size(); ++i) {
    add((*data.names)[i].name, data.columns[i].layout.format);
  }
  root.get()->n_children = static_cast<int64_t>(node->kid_ptrs.size());
  root.get()->children = node->kid_ptrs.data();
  return root;
}

// ---- array --------------------------------------------------------------------------------------------------------

struct ArrayNode {
  std::shared_ptr<const ArrowBatchData> keep_alive;
  std::vector<const void*> buffers;
  std::vector<std::unique_ptr<ArrowArray>> kids;
  std::vector<ArrowArray*> kid_ptrs;
};

ArrowArray makeArray(
    const std::shared_ptr<const ArrowBatchData>& data, int64_t length, std::vector<const void*> buffers) {
  auto* node = new ArrayNode{data, std::move(buffers), {}, {}};
  ArrowArray array{};
  array.length = length;
  array.n_buffers = static_cast<int64_t>(node->buffers.size());
  array.buffers = node->buffers.data();
  array.release = releaseNode<ArrowArray, ArrayNode>;
  array.private_data = node;
  return array;
}

PJ::sdk::ArrowArrayHolder buildArray(const std::shared_ptr<const ArrowBatchData>& data) {
  const auto length = static_cast<int64_t>(data->timestamps.size());
  PJ::sdk::ArrowArrayHolder root(makeArray(data, length, {nullptr}));
  auto* node = static_cast<ArrayNode*>(root.get()->private_data);
  auto add = [&](std::vector<const void*> buffers) {
    node->kids.push_back(std::make_unique<ArrowArray>(makeArray(data, length, std::move(buffers))));
    node->kid_ptrs.push_back(node->kids.back().get());
  };
  add({nullptr, data->timestamps.data()});
  for (const ArrowBatchData::Column& column : data->columns) {
    if (column.is_string) {
      add({nullptr, column.offsets.data(), textBuffer(column)});
    } else {
      add({nullptr, column.values.get()});
    }
  }
  root.get()->n_children = static_cast<int64_t>(node->kid_ptrs.size());
  root.get()->children = node->kid_ptrs.data();
  return root;
}

// ---- stream -------------------------------------------------------------------------------------------------------

struct StreamState {
  std::shared_ptr<const ArrowBatchData> data;
  bool delivered = false;
};

int streamGetSchema(ArrowArrayStream* stream, ArrowSchema* out) {
  try {
    const auto* state = static_cast<StreamState*>(stream->private_data);
    *out = buildSchema(*state->data).release();
    return 0;
  } catch (...) {
    return ENOMEM;
  }
}

int streamGetNext(ArrowArrayStream* stream, ArrowArray* out) {
  try {
    auto* state = static_cast<StreamState*>(stream->private_data);
    if (state->delivered) {
      *out = ArrowArray{};  // release == nullptr marks the end of the stream
      return 0;
    }
    *out = buildArray(state->data).release();
    state->delivered = true;
    return 0;
  } catch (...) {
    return ENOMEM;
  }
}

const char* streamGetLastError(ArrowArrayStream* /*stream*/) {
  return nullptr;
}

void streamRelease(ArrowArrayStream* stream) {
  if (stream == nullptr || stream->release == nullptr) {
    return;
  }
  delete static_cast<StreamState*>(stream->private_data);
  stream->release = nullptr;
}

}  // namespace

ArrowBatch::ArrowBatch(std::vector<BatchColumn> columns, size_t max_rows)
    : columns_(std::make_shared<const std::vector<BatchColumn>>(std::move(columns))),
      max_rows_(std::max<size_t>(max_rows, 1)),
      data_(makeData(columns_, max_rows_)) {}

ArrowBatch::~ArrowBatch() = default;
ArrowBatch::ArrowBatch(ArrowBatch&&) noexcept = default;
ArrowBatch& ArrowBatch::operator=(ArrowBatch&&) noexcept = default;

bool ArrowBatch::addRow(
    int64_t timestamp_ns, const ap::SampleValue* values, const std::vector<size_t>& source_columns) {
  ArrowBatchData& data = *data_;
  const size_t row = data.timestamps.size();
  PJ_ASSERT(row < max_rows_, "ArrowBatch: a full batch must be taken before the next row");
  data.timestamps.push_back(timestamp_ns);
  for (size_t i = 0; i < data.columns.size(); ++i) {
    ArrowBatchData::Column& column = data.columns[i];
    const ap::SampleValue& value = values[source_columns[i]];
    if (!column.is_string) {
      column.layout.write(column.values.get() + row * column.layout.width, value);
      continue;
    }
    const auto* text = std::get_if<std::string_view>(&value);
    if (text != nullptr) {
      column.text.insert(column.text.end(), text->begin(), text->end());
    }
    column.offsets.push_back(static_cast<int32_t>(column.text.size()));
  }
  return row + 1 == max_rows_;
}

bool ArrowBatch::empty() const {
  return data_->timestamps.empty();
}

PJ::sdk::ArrowStreamHolder ArrowBatch::takeStream() {
  std::shared_ptr<const ArrowBatchData> batch(std::move(data_));
  data_ = makeData(columns_, max_rows_);

  ArrowArrayStream stream{};
  stream.get_schema = streamGetSchema;
  stream.get_next = streamGetNext;
  stream.get_last_error = streamGetLastError;
  stream.release = streamRelease;
  stream.private_data = new StreamState{std::move(batch), false};
  return PJ::sdk::ArrowStreamHolder(stream);
}

}  // namespace ardupilot_detail
