// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

#include "pj_drone_core/ardupilot_new/walk/layout.hpp"
#include "pj_drone_core/ardupilot_new/walk/row_view.hpp"

namespace pj_drone::ardupilot_new {

namespace detail {

template <class T>
struct OptionalOf {
  using type = T;
  static constexpr bool kOptional = false;
};
template <class T>
struct OptionalOf<std::optional<T>> {
  using type = T;
  static constexpr bool kOptional = true;
};

inline bool isInteger(ValueType type) {
  switch (type) {
    case ValueType::kInt8:
    case ValueType::kUint8:
    case ValueType::kInt16:
    case ValueType::kUint16:
    case ValueType::kInt32:
    case ValueType::kUint32:
    case ValueType::kInt64:
    case ValueType::kUint64:
      return true;
    case ValueType::kFloat32:
    case ValueType::kFloat64:
    case ValueType::kString:
      return false;
  }
  return false;
}

/// Whether a field of `format` can be read as a `T`.
template <class T>
bool accepts(const FormatInfo& format) {
  const bool number = format.kind == FieldKind::kNumber;
  if constexpr (std::is_same_v<T, std::string_view>) {
    return format.kind == FieldKind::kString;
  } else if constexpr (std::is_same_v<T, double>) {
    return number;  // any number, as a double
  } else if constexpr (std::is_same_v<T, float>) {
    return number && format.native == ValueType::kFloat32;
  } else if constexpr (std::is_same_v<T, char>) {
    return number && format.size == 1;  // 'b' 'B' 'M': a one-byte id
  } else if constexpr (std::is_same_v<T, uint8_t>) {
    return number && format.native == ValueType::kUint8;
  } else if constexpr (std::is_same_v<T, uint16_t>) {
    return number && format.native == ValueType::kUint16;
  } else if constexpr (std::is_same_v<T, uint32_t>) {
    return number && format.native == ValueType::kUint32;
  } else if constexpr (std::is_same_v<T, int64_t>) {
    return number && isInteger(format.native);  // any integer
  } else {
    static_assert(sizeof(T) == 0, "FieldBinding: unsupported type");
    return false;
  }
}

template <class T>
T readAs(const RowView& row, int field) {
  if constexpr (std::is_same_v<T, std::string_view>) {
    return row.text(field);
  } else if constexpr (std::is_same_v<T, double>) {
    return row.number(field);
  } else {
    return std::visit(
        [](auto v) -> T {
          if constexpr (std::is_same_v<decltype(v), std::string_view>) {
            return T{};
          } else {
            return static_cast<T>(v);
          }
        },
        row.value(field));
  }
}

}  // namespace detail

/// One field of one message, found by name and checked against the type it is read as. Bind it in
/// Collector::wants() and read it in Collector::onRow():
///
///   FieldBinding<double> alt_{"BARO.Alt"};                       // required: bind() fails without it
///   FieldBinding<std::optional<uint32_t>> checks_{"ARM.ArmChecks"};  // optional: read() gives nullopt without it
///
/// T is std::string_view (a string field), double (any number), float, char (a one-byte id), uint8_t, uint16_t,
/// uint32_t (the field's native type) or int64_t (any integer), or std::optional of one of them. The binding keeps
/// the field per message id, so one binding serves every id the message has.
template <class T>
class FieldBinding {
  using Value = typename detail::OptionalOf<T>::type;
  static constexpr bool kOptional = detail::OptionalOf<T>::kOptional;
  static constexpr int16_t kUnbound = -2;  // not this binding's message
  static constexpr int16_t kMissing = -1;  // this message, without the (optional) field

 public:
  /// `message_dot_field` is "MESSAGE.Field", e.g. "BARO.Alt".
  explicit FieldBinding(std::string_view message_dot_field) {
    const size_t dot = message_dot_field.find('.');
    message_ = std::string(message_dot_field.substr(0, dot));
    field_ = dot == std::string_view::npos ? std::string() : std::string(message_dot_field.substr(dot + 1));
    index_.fill(kUnbound);
  }

  /// True when `layout` is this binding's message and has the field in a type T can read; for an optional binding,
  /// true for this message whether or not it has the field.
  bool bind(const MessageLayout& layout) {
    int16_t& index = index_[layout.id];
    index = kUnbound;
    if (layout.name != message_) {
      return false;
    }
    const int found = layout.findField(field_);
    if (found >= 0 && detail::accepts<Value>(*layout.fields[static_cast<size_t>(found)].format)) {
      index = static_cast<int16_t>(found);
      return true;
    }
    if constexpr (kOptional) {
      index = kMissing;
      return true;
    }
    return false;
  }

  /// True when the row's message is one this binding was bound to.
  bool bound(const RowView& row) const {
    return index_[row.layout().id] != kUnbound;
  }

  /// The bound field's layout in `row`'s message (where its bytes sit); the field must be there.
  const FieldLayout& field(const RowView& row) const {
    return row.layout().fields[static_cast<size_t>(index_[row.layout().id])];
  }

  /// The field of `row`, whose message must be bound.
  T read(const RowView& row) const {
    const int16_t index = index_[row.layout().id];
    if constexpr (kOptional) {
      if (index < 0) {
        return std::nullopt;
      }
    }
    return detail::readAs<Value>(row, index);
  }

 private:
  std::string message_;
  std::string field_;
  std::array<int16_t, 256> index_;
};

/// Binds every binding to `layout` (none is skipped) and returns true when all of them bound.
template <class... Bindings>
bool bindAll(const MessageLayout& layout, Bindings&... bindings) {
  bool all = true;
  ((all = bindings.bind(layout) && all), ...);
  return all;
}

}  // namespace pj_drone::ardupilot_new
