// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/builtin_collectors.hpp"

#include <algorithm>
#include <array>
#include <unordered_map>
#include <utility>

namespace pj_drone::ardupilot_new {

namespace {

constexpr size_t kMaxEmbeddedFileSize = size_t{256} * 1024 * 1024;  // a file longer than this is not indexed

/// The offset a collection's timestamps get: the boot clock to UTC when asked for and the log has a GPS time.
int64_t clockOffsetNs(const CollectOptions& options, const LogInfo& info) {
  return options.use_gps_time ? info.gps_offset_ns.value_or(0) : 0;
}

class ParameterCollector : public Collector {
 public:
  std::vector<std::string> names() const override {
    return {"PARM"};
  }
  void bind(const MessageSchema& schema) override {
    columns_[schema.id] = {schema.findField("Name", formatIsString), schema.findField("Value", ValueType::kFloat32)};
  }
  Action onRow(const RowView& row) override {
    const Columns& c = columns_[row.schema().id];
    if (c.name < 0) {
      return Action::kContinue;
    }
    const std::string_view name = row.str(c.name);
    if (name.empty()) {
      return Action::kContinue;
    }
    const double value = c.value >= 0 ? row.number(c.value) : 0.0;
    const auto known = index_.find(std::string(name));
    if (known != index_.end()) {
      parameters_[known->second].value = value;
    } else {
      index_.emplace(std::string(name), parameters_.size());
      parameters_.push_back({std::string(name), value});
    }
    return Action::kContinue;
  }
  std::vector<Parameter> take() {
    return std::move(parameters_);
  }

 private:
  struct Columns {
    int name = -1;
    int value = -1;
  };
  std::array<Columns, 256> columns_;
  std::vector<Parameter> parameters_;
  std::unordered_map<std::string, size_t> index_;
};

class MessageCollector : public Collector {
 public:
  explicit MessageCollector(const CollectOptions& options) : options_(options) {}

  std::vector<std::string> names() const override {
    return {"MSG"};
  }
  void bind(const MessageSchema& schema) override {
    columns_[schema.id] = {schema.findField("Message", formatIsString), schema.findField("Severity", formatIsNumber)};
  }
  Action onRow(const RowView& row) override {
    const Columns& c = columns_[row.schema().id];
    if (c.text < 0) {
      return Action::kContinue;
    }
    const std::string_view text = row.str(c.text);
    if (text.empty()) {
      return Action::kContinue;
    }
    const int severity = c.severity >= 0 ? static_cast<int>(row.number(c.severity)) : -1;
    messages_.push_back({row.rawTimestampNs(), std::string(text), severity});
    return Action::kContinue;
  }
  void finish(const LogInfo& info, ByteSpan) override {
    const int64_t offset = clockOffsetNs(options_, info);
    for (LogMessage& message : messages_) {
      message.timestamp_ns += offset;
    }
  }
  std::vector<LogMessage> take() {
    return std::move(messages_);
  }

 private:
  struct Columns {
    int text = -1;
    int severity = -1;
  };
  CollectOptions options_;
  std::array<Columns, 256> columns_;
  std::vector<LogMessage> messages_;
};

class ArmCollector : public Collector {
 public:
  explicit ArmCollector(const CollectOptions& options) : options_(options) {}

  std::vector<std::string> names() const override {
    return {"ARM"};
  }
  void bind(const MessageSchema& schema) override {
    columns_[schema.id] = {
        schema.findField("ArmState", formatIsNumber), schema.findField("ArmChecks", formatIsNumber),
        schema.findField("Forced", formatIsNumber), schema.findField("Method", formatIsNumber)};
  }
  Action onRow(const RowView& row) override {
    const Columns& c = columns_[row.schema().id];
    if (c.state < 0) {
      return Action::kContinue;
    }
    ArmChange change;
    change.timestamp_ns = row.rawTimestampNs();
    change.armed = row.number(c.state) != 0.0;
    if (c.checks >= 0) {
      change.checks = static_cast<uint32_t>(row.number(c.checks));
    }
    if (c.forced >= 0) {
      change.forced = row.number(c.forced) != 0.0;
    }
    if (c.method >= 0) {
      change.method = static_cast<int>(row.number(c.method));
    }
    changes_.push_back(change);
    return Action::kContinue;
  }
  void finish(const LogInfo& info, ByteSpan) override {
    const int64_t offset = clockOffsetNs(options_, info);
    for (ArmChange& change : changes_) {
      change.timestamp_ns += offset;
    }
  }
  std::vector<ArmChange> take() {
    return std::move(changes_);
  }

 private:
  struct Columns {
    int state = -1;
    int checks = -1;
    int forced = -1;
    int method = -1;
  };
  CollectOptions options_;
  std::array<Columns, 256> columns_;
  std::vector<ArmChange> changes_;
};

class ModeCollector : public Collector {
 public:
  explicit ModeCollector(const CollectOptions& options) : options_(options) {}

  std::vector<std::string> names() const override {
    return {"MODE"};
  }
  void bind(const MessageSchema& schema) override {
    columns_[schema.id] = {
        schema.findField("Mode", formatIsUnsignedByte), schema.findField("Rsn", formatIsUnsignedByte)};
  }
  Action onRow(const RowView& row) override {
    const Columns& c = columns_[row.schema().id];
    if (c.mode < 0) {
      return Action::kContinue;
    }
    ModeChange change;
    change.timestamp_ns = row.rawTimestampNs();
    change.mode = row.raw<uint8_t>(c.mode);
    if (c.reason >= 0) {
      change.reason = static_cast<int>(row.number(c.reason));
    }
    changes_.push_back(std::move(change));
    return Action::kContinue;
  }
  /// One log is named by one table as a whole, and the vehicle is only final now.
  void finish(const LogInfo& info, ByteSpan) override {
    const int64_t offset = clockOffsetNs(options_, info);
    const ModeOverride* table = resolveModeOverride(options_.mode_overrides, info.vehicle);
    for (ModeChange& change : changes_) {
      change.timestamp_ns += offset;
      change.name = modeLabel(table, change.mode);
    }
  }
  std::vector<ModeChange> take() {
    return std::move(changes_);
  }

 private:
  struct Columns {
    int mode = -1;
    int reason = -1;
  };
  CollectOptions options_;
  std::array<Columns, 256> columns_;
  std::vector<ModeChange> changes_;
};

class FileCollector : public Collector {
 public:
  std::vector<std::string> names() const override {
    return {"FILE"};
  }
  void bind(const MessageSchema& schema) override {
    columns_[schema.id] = {
        schema.findField("FileName", formatIsString), schema.findField("Offset", ValueType::kUint32),
        schema.findField("Length", formatIsUnsignedByte), schema.findField("Data")};
  }
  Action onRow(const RowView& row) override {
    const Columns& c = columns_[row.schema().id];
    if (c.name < 0 || c.offset < 0 || c.length < 0 || c.data < 0) {
      return Action::kContinue;
    }
    const std::string_view name = row.str(c.name);
    const uint8_t declared = row.raw<uint8_t>(c.length);
    const FieldSchema& data = row.schema().fields[static_cast<size_t>(c.data)];
    const size_t stored = std::min({static_cast<size_t>(declared), size_t{64}, static_cast<size_t>(data.size)});
    if (name.empty() || stored == 0) {
      return Action::kContinue;
    }
    FileChunk chunk;
    chunk.offset = row.raw<uint32_t>(c.offset);
    chunk.declared_length = declared;
    chunk.length = static_cast<uint8_t>(stored);
    chunk.log_pos = row.logPosition() + data.offset;
    chunks_[std::string(name)].push_back(chunk);
    return Action::kContinue;
  }
  /// Lays the chunks out and takes the digest of each file; this is the only place the walk's result needs the log's
  /// bytes again, and only the chunks' own bytes.
  void finish(const LogInfo&, ByteSpan log) override {
    for (auto& [name, chunks] : chunks_) {
      EmbeddedFile file;
      file.raw_name = name;
      file.name = sanitizeFileName(name);
      file.chunks = std::move(chunks);
      layoutEmbeddedFile(file);
      if (file.size > kMaxEmbeddedFileSize) {
        continue;
      }
      file.sha256 = embeddedFileDigest(file, log.data, log.size);
      if (!file.sha256.empty()) {
        files_.push_back(std::move(file));
      }
    }
    chunks_.clear();
    std::sort(
        files_.begin(), files_.end(), [](const EmbeddedFile& a, const EmbeddedFile& b) { return a.name < b.name; });
  }
  std::vector<EmbeddedFile> take() {
    return std::move(files_);
  }

 private:
  struct Columns {
    int name = -1;
    int offset = -1;
    int length = -1;
    int data = -1;
  };
  std::array<Columns, 256> columns_;
  std::unordered_map<std::string, std::vector<FileChunk>> chunks_;
  std::vector<EmbeddedFile> files_;
};

}  // namespace

struct BuiltinCollectors::Impl {
  std::unique_ptr<ParameterCollector> parameters;
  std::unique_ptr<FileCollector> files;
  std::unique_ptr<MessageCollector> messages;
  std::unique_ptr<ArmCollector> arm;
  std::unique_ptr<ModeCollector> modes;
};

BuiltinCollectors::BuiltinCollectors(const CollectOptions& options) : impl_(std::make_unique<Impl>()) {
  if (has(options.want, Want::kParameters)) {
    impl_->parameters = std::make_unique<ParameterCollector>();
    pointers_.push_back(impl_->parameters.get());
  }
  if (has(options.want, Want::kFiles)) {
    impl_->files = std::make_unique<FileCollector>();
    pointers_.push_back(impl_->files.get());
  }
  if (has(options.want, Want::kMessages)) {
    impl_->messages = std::make_unique<MessageCollector>(options);
    pointers_.push_back(impl_->messages.get());
  }
  if (has(options.want, Want::kArm)) {
    impl_->arm = std::make_unique<ArmCollector>(options);
    pointers_.push_back(impl_->arm.get());
  }
  if (has(options.want, Want::kModes)) {
    impl_->modes = std::make_unique<ModeCollector>(options);
    pointers_.push_back(impl_->modes.get());
  }
}

BuiltinCollectors::~BuiltinCollectors() = default;

Extracted BuiltinCollectors::take() {
  Extracted data;
  if (impl_->parameters) {
    data.parameters = impl_->parameters->take();
  }
  if (impl_->files) {
    data.files = impl_->files->take();
  }
  if (impl_->messages) {
    data.messages = impl_->messages->take();
  }
  if (impl_->arm) {
    data.arm_changes = impl_->arm->take();
  }
  if (impl_->modes) {
    data.mode_changes = impl_->modes->take();
  }
  return data;
}

}  // namespace pj_drone::ardupilot_new
