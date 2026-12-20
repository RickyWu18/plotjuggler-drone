// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/walk/walk.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "../bin_builder.hpp"
#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"
#include "pj_drone_core/ardupilot/walk/format.hpp"
#include "pj_drone_core/ardupilot/walk/layout.hpp"
#include "pj_drone_core/ardupilot/walk/value_codec.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

// The payload of a FMT row, as layoutFromFmt() takes it (the 3-byte header is not part of it).
std::optional<MessageLayout> layoutOf(
    uint8_t type, uint8_t length, const char* name, const char* format, const char* labels) {
  bb::Bytes row;
  bb::fmt(row, type, length, name, format, labels);
  return layoutFromFmt(row.data() + 3);
}

}  // namespace

// ---- Format table ----

TEST(Format, EveryFormatCharacterOfApLoggerIsKnown) {
  struct Expected {
    char fmt;
    uint8_t size;
    FieldKind kind;
    ValueType native;
  };
  const Expected expected[] = {
      {'a', 64, FieldKind::kArray, ValueType::kInt16},   {'b', 1, FieldKind::kNumber, ValueType::kInt8},
      {'B', 1, FieldKind::kNumber, ValueType::kUint8},   {'h', 2, FieldKind::kNumber, ValueType::kInt16},
      {'H', 2, FieldKind::kNumber, ValueType::kUint16},  {'i', 4, FieldKind::kNumber, ValueType::kInt32},
      {'I', 4, FieldKind::kNumber, ValueType::kUint32},  {'f', 4, FieldKind::kNumber, ValueType::kFloat32},
      {'n', 4, FieldKind::kString, ValueType::kString},  {'N', 16, FieldKind::kString, ValueType::kString},
      {'Z', 64, FieldKind::kString, ValueType::kString}, {'c', 2, FieldKind::kNumber, ValueType::kInt16},
      {'C', 2, FieldKind::kNumber, ValueType::kUint16},  {'e', 4, FieldKind::kNumber, ValueType::kInt32},
      {'E', 4, FieldKind::kNumber, ValueType::kUint32},  {'L', 4, FieldKind::kNumber, ValueType::kInt32},
      {'M', 1, FieldKind::kNumber, ValueType::kUint8},   {'q', 8, FieldKind::kNumber, ValueType::kInt64},
      {'Q', 8, FieldKind::kNumber, ValueType::kUint64},  {'d', 8, FieldKind::kNumber, ValueType::kFloat64},
      {'g', 2, FieldKind::kNumber, ValueType::kFloat32},
  };
  for (const Expected& e : expected) {
    const FormatInfo* info = formatInfo(e.fmt);
    ASSERT_NE(info, nullptr) << e.fmt;
    EXPECT_EQ(info->fmt, e.fmt);
    EXPECT_EQ(info->size, e.size) << e.fmt;
    EXPECT_EQ(info->kind, e.kind) << e.fmt;
    EXPECT_EQ(info->native, e.native) << e.fmt;
    EXPECT_EQ(info->half, e.fmt == 'g') << e.fmt;
  }
  EXPECT_EQ(formatInfo('?'), nullptr);
  EXPECT_EQ(formatInfo('\0'), nullptr);
}

TEST(Format, ImplicitScales) {
  EXPECT_DOUBLE_EQ(formatInfo('c')->implicit_scale, 1e-2);
  EXPECT_DOUBLE_EQ(formatInfo('C')->implicit_scale, 1e-2);
  EXPECT_DOUBLE_EQ(formatInfo('e')->implicit_scale, 1e-4);
  EXPECT_DOUBLE_EQ(formatInfo('E')->implicit_scale, 1e-4);
  EXPECT_DOUBLE_EQ(formatInfo('L')->implicit_scale, 1e-7);
  EXPECT_DOUBLE_EQ(formatInfo('f')->implicit_scale, 1.0);
}

TEST(Format, HalfFloatReadsAsFloat) {
  const uint8_t one[] = {0x00, 0x3C};  // 1.0 as an IEEE 754 half
  EXPECT_EQ(std::get<float>(readNative(one, *formatInfo('g'))), 1.0f);
  EXPECT_DOUBLE_EQ(readNumber(one, *formatInfo('g')), 1.0);
}

TEST(Format, HalfFloatCoversSignsSubnormalsAndSpecials) {
  const auto half = [](uint16_t bits) {
    const uint8_t bytes[] = {static_cast<uint8_t>(bits), static_cast<uint8_t>(bits >> 8)};
    return readNumber(bytes, *formatInfo('g'));
  };
  EXPECT_EQ(half(0xC000), -2.0);
  EXPECT_EQ(half(0x3555), 0.333251953125);
  EXPECT_EQ(half(0x7BFF), 65504.0);  // the largest finite half
  EXPECT_EQ(half(0x0000), 0.0);
  EXPECT_FALSE(std::signbit(half(0x0000)));
  EXPECT_EQ(half(0x8000), 0.0);
  EXPECT_TRUE(std::signbit(half(0x8000)));
  EXPECT_EQ(half(0x0001), std::ldexp(1.0, -24));         // the smallest subnormal
  EXPECT_EQ(half(0x03FF), 1023 * std::ldexp(1.0, -24));  // the largest subnormal
  EXPECT_EQ(half(0x8001), -std::ldexp(1.0, -24));
  EXPECT_EQ(half(0x0400), std::ldexp(1.0, -14));  // the smallest normal
  EXPECT_EQ(half(0x7C00), std::numeric_limits<double>::infinity());
  EXPECT_EQ(half(0xFC00), -std::numeric_limits<double>::infinity());
  EXPECT_TRUE(std::isnan(half(0x7E00)));
}

// ---- Layout ----

TEST(Layout, ReadsFieldsOffsetsAndTheTimeColumn) {
  const std::optional<MessageLayout> l = layoutOf(7, 3 + 8 + 4 + 16, "ABCD", "QfN", "TimeUS,X,Name");
  ASSERT_TRUE(l.has_value());
  EXPECT_EQ(l->id, 7);
  EXPECT_EQ(l->name, "ABCD");
  EXPECT_EQ(l->payload_size, 28);
  EXPECT_EQ(l->time_field, 0);
  ASSERT_EQ(l->fields.size(), 3u);
  EXPECT_EQ(l->fields[1].offset, 8);
  EXPECT_EQ(l->fields[2].offset, 12);
  EXPECT_EQ(l->fields[2].name, "Name");
  EXPECT_EQ(l->findField("X"), 1);
  EXPECT_EQ(l->findField("Nope"), -1);
}

TEST(Layout, ATimeColumnMustBeAQ) {
  EXPECT_EQ(layoutOf(7, 3 + 4, "ABCD", "I", "TimeUS")->time_field, -1);
  EXPECT_EQ(layoutOf(7, 3 + 8, "ABCD", "q", "TimeUS")->time_field, -1);
}

TEST(Layout, AnUnknownFormatCharacterGivesNoLayout) {
  EXPECT_FALSE(layoutOf(7, 3 + 8 + 4, "ABCD", "Q?", "TimeUS,X").has_value());
}

TEST(Layout, SameDefinitionComparesLengthNameAndFields) {
  const MessageLayout a = *layoutOf(7, 16, "ABCD", "QBf", "TimeUS,I,X");
  EXPECT_TRUE(a.sameDefinition(*layoutOf(7, 16, "ABCD", "QBf", "TimeUS,I,X")));
  EXPECT_FALSE(a.sameDefinition(*layoutOf(7, 16, "ABCD", "QBf", "TimeUS,I,Y")));
  EXPECT_FALSE(a.sameDefinition(*layoutOf(7, 16, "ABCD", "QBd", "TimeUS,I,X")));
  EXPECT_FALSE(a.sameDefinition(*layoutOf(7, 17, "ABCD", "QBf", "TimeUS,I,X")));
}

// ---- FieldBinding ----

TEST(FieldBinding, BindsByMessageNameFieldNameAndType) {
  const MessageLayout l = *layoutOf(7, 3 + 8 + 1 + 4, "ABCD", "QBI", "TimeUS,Id,Ms");
  FieldBinding<uint8_t> id{"ABCD.Id"};
  FieldBinding<uint32_t> ms{"ABCD.Ms"};
  FieldBinding<uint16_t> ms_as_u16{"ABCD.Ms"};
  FieldBinding<std::string_view> id_as_text{"ABCD.Id"};
  FieldBinding<double> other{"EFGH.Id"};
  FieldBinding<double> missing{"ABCD.Nope"};
  EXPECT_TRUE(id.bind(l));
  EXPECT_TRUE(ms.bind(l));
  EXPECT_FALSE(ms_as_u16.bind(l));
  EXPECT_FALSE(id_as_text.bind(l));
  EXPECT_FALSE(other.bind(l));
  EXPECT_FALSE(missing.bind(l));
}

TEST(FieldBinding, AnOptionalFieldBindsWithoutTheField) {
  const MessageLayout l = *layoutOf(7, 3 + 8 + 1, "ABCD", "QB", "TimeUS,Id");
  FieldBinding<std::optional<double>> missing{"ABCD.Nope"};
  FieldBinding<std::optional<double>> other{"EFGH.Nope"};
  EXPECT_TRUE(missing.bind(l));
  EXPECT_FALSE(other.bind(l));

  const uint8_t payload[9] = {};
  const RowView row(l, payload, 0, std::nullopt);
  EXPECT_TRUE(missing.bound(row));
  EXPECT_FALSE(missing.read(row).has_value());
}

TEST(FieldBinding, ReadsTheRowsField) {
  const MessageLayout l = *layoutOf(7, 3 + 8 + 2 + 4, "ABCD", "QhN", "TimeUS,X,Name");
  bb::Bytes payload;
  bb::put<uint64_t>(payload, 1);
  bb::put<int16_t>(payload, -5);
  bb::putStr(payload, "abc", 16);
  const RowView row(l, payload.data(), 100, 1000);
  FieldBinding<double> x{"ABCD.X"};
  FieldBinding<int64_t> x_int{"ABCD.X"};
  FieldBinding<std::string_view> name{"ABCD.Name"};
  ASSERT_TRUE(bindAll(l, x, x_int, name));
  EXPECT_DOUBLE_EQ(x.read(row), -5.0);
  EXPECT_EQ(x_int.read(row), -5);
  EXPECT_EQ(name.read(row), "abc");
  EXPECT_EQ(name.field(row).offset, 10);
  EXPECT_EQ(row.logPosition(), 100u);
  EXPECT_EQ(row.timeNs(), 1000);
}

TEST(FieldBinding, BindAllBindsEveryOne) {
  const MessageLayout l = *layoutOf(7, 3 + 8 + 1, "ABCD", "QB", "TimeUS,Id");
  FieldBinding<double> missing{"ABCD.Nope"};
  FieldBinding<double> id{"ABCD.Id"};
  EXPECT_FALSE(bindAll(l, missing, id));  // false, but `id` is bound all the same
  const uint8_t payload[9] = {};
  EXPECT_TRUE(id.bound(RowView(l, payload, 0, std::nullopt)));
}

// ---- walk() ----

namespace {

constexpr uint8_t kAtt = 15;
constexpr uint8_t kNoTime = 16;

void attFormat(bb::Bytes& out) {
  bb::fmt(out, kAtt, 3 + 8 + 2, "ATT", "Qh", "TimeUS,Roll");
}

void attRow(bb::Bytes& out, uint64_t time_us, int16_t roll) {
  bb::header(out, kAtt);
  bb::put<uint64_t>(out, time_us);
  bb::put<int16_t>(out, roll);
}

/// Records what the walk asks and hands it; takes every message, or only `only`.
class Recorder : public Collector {
 public:
  explicit Recorder(std::string only = {}, Action after_first = Action::kContinue)
      : only_(std::move(only)), after_first_(after_first) {}

  bool wants(const MessageLayout& layout) override {
    asked.push_back(layout.name);
    layouts.push_back(&layout);
    return only_.empty() || layout.name == only_;
  }
  Action onRow(const RowView& row) override {
    rows.push_back(row.layout().name);
    times.push_back(row.timeNs());
    return rows.size() == 1 ? after_first_ : Action::kContinue;
  }
  void finish(const WalkResult& result) override {
    finished = result.status;
    finish_layouts = result.layouts.size();
    first_layout_at_finish = layouts.empty() ? std::string() : layouts.front()->name;  // valid until the walk returns
  }

  std::vector<std::string> asked;
  std::vector<const MessageLayout*> layouts;
  std::vector<std::string> rows;
  std::vector<std::optional<int64_t>> times;
  std::optional<Status> finished;
  size_t finish_layouts = 0;
  std::string first_layout_at_finish;

 private:
  std::string only_;
  Action after_first_;
};

WalkResult walkLog(const bb::Bytes& log, const std::vector<Collector*>& collectors) {
  return walk({log.data(), log.size()}, collectors);
}

}  // namespace

TEST(Walk, AsksEveryCollectorOncePerNewIdAndCountsConflicts) {
  bb::Bytes log;
  attFormat(log);
  attFormat(log);                                              // a repeat: not asked again
  bb::fmt(log, kAtt, 3 + 8 + 2, "ATT", "Qh", "TimeUS,Pitch");  // a conflict: not asked either
  attRow(log, 1, 0);
  Recorder a, b;
  const WalkResult result = walkLog(log, {&a, &b});
  EXPECT_EQ(a.asked, (std::vector<std::string>{"ATT"}));
  EXPECT_EQ(b.asked, (std::vector<std::string>{"ATT"}));
  EXPECT_EQ(result.fmt_conflicts, 1u);
  ASSERT_EQ(result.layouts.size(), 1u);
  EXPECT_EQ(result.layouts[0].fields[1].name, "Roll");
  EXPECT_EQ(a.rows.size(), 1u);
}

TEST(Walk, AValidFmtAfterAnInvalidOneDefinesTheId) {
  bb::Bytes log;
  bb::fmt(log, kAtt, 3 + 8 + 2, "ATT", "Q?", "TimeUS,Roll");  // unknown format character: no layout
  attRow(log, 1, 0);                                          // not framed: stepped over byte by byte
  attFormat(log);
  attRow(log, 2, 0);
  bb::fmt(log, kAtt, 3 + 8 + 2, "ATT", "Q?", "TimeUS,Roll");  // invalid again: an error, not a conflict
  Recorder recorder;
  const WalkResult result = walkLog(log, {&recorder});
  EXPECT_EQ(recorder.asked, (std::vector<std::string>{"ATT"}));
  EXPECT_EQ(recorder.rows.size(), 1u);
  EXPECT_EQ(result.fmt_errors, 2u);
  EXPECT_EQ(result.fmt_conflicts, 0u);
  EXPECT_EQ(result.rows, 1u);
  EXPECT_EQ(result.skipped_bytes, 3u + 8 + 2);  // the whole packet before the valid FMT row
}

TEST(Walk, OnlyWantedMessagesAreDeliveredButEveryRowIsCounted) {
  bb::Bytes log;
  attFormat(log);
  bb::fmt(log, kNoTime, 3 + 1, "NOTM", "B", "Value");
  attRow(log, 1, 0);
  bb::header(log, kNoTime);
  bb::put<uint8_t>(log, 1);
  Recorder att("ATT");
  const WalkResult result = walkLog(log, {&att});
  EXPECT_EQ(att.rows, (std::vector<std::string>{"ATT"}));
  EXPECT_EQ(result.rows, 2u);
}

TEST(Walk, ARowHasItsOwnTimeOrNone) {
  bb::Bytes log;
  attFormat(log);
  bb::fmt(log, kNoTime, 3 + 1, "NOTM", "B", "Value");
  attRow(log, 7, 0);
  bb::header(log, kNoTime);
  bb::put<uint8_t>(log, 1);
  Recorder all;
  walkLog(log, {&all});
  ASSERT_EQ(all.times.size(), 2u);
  EXPECT_EQ(all.times[0], 7000);
  EXPECT_FALSE(all.times[1].has_value());  // not the time of the row before
}

TEST(Walk, LayoutsStayWhereTheyWereHandedOut) {
  bb::Bytes log;
  for (uint8_t id = 1; id < 60; id++) {
    bb::fmt(log, id, 3 + 8, ("M" + std::to_string(id)).c_str(), "Q", "TimeUS");
  }
  Recorder all;
  walkLog(log, {&all});
  ASSERT_EQ(all.layouts.size(), 59u);
  EXPECT_EQ(all.first_layout_at_finish, "M1");  // still valid after 58 more layouts
  EXPECT_EQ(all.finish_layouts, 59u);
}

TEST(Walk, ActionsEndOrNarrowTheWalk) {
  bb::Bytes log;
  attFormat(log);
  for (int i = 0; i < 5; i++) {
    attRow(log, static_cast<uint64_t>(i), 0);
  }
  Recorder quitter("", Action::kUnsubscribe), stays;
  EXPECT_EQ(walkLog(log, {&quitter, &stays}).status, Status::kOk);
  EXPECT_EQ(quitter.rows.size(), 1u);
  EXPECT_EQ(stays.rows.size(), 5u);

  Recorder stopper("", Action::kStop), after;
  EXPECT_EQ(walkLog(log, {&stopper, &after}).status, Status::kStopped);
  EXPECT_EQ(after.rows.size(), 0u);  // the stopping row goes no further
  EXPECT_EQ(after.finished, Status::kStopped);

  Recorder failer("", Action::kFail);
  EXPECT_EQ(walkLog(log, {&failer}).status, Status::kFailed);
  EXPECT_EQ(failer.finished, Status::kFailed);
}
