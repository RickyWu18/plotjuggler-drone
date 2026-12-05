#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "catalog.hpp"

namespace pj_drone::trajectory {

/// The panel: owns the settings and draws them with what the plugin reports (catalog, time span, status).
class TrajectoryDialog : public PJ::DialogPluginTyped {
 public:
  std::string manifest() const override;
  std::string ui_content() const override;
  std::string widget_data() override;

  bool onToggled(std::string_view name, bool checked) override;
  bool onIndexChanged(std::string_view name, int index) override;
  bool onRangeChanged(std::string_view name, int lower, int upper) override;
  /// A drop on a group (or on one of its fields) fills the group's fields in order from the first one, up to the
  /// group's size. A single series goes to the field it was dropped on, or to the first empty one when dropped on the
  /// group.
  bool onDroppedItems(std::string_view name, const std::vector<DroppedItem>& items) override;
  bool onTextChanged(std::string_view name, std::string_view text) override;
  bool onClicked(std::string_view name) override;
  /// The host does not say when data is loaded under an open panel, so the panel polls once a second.
  bool onTick() override;

  std::string saveConfig() const override;
  bool loadConfig(std::string_view config_json) override;

  const Settings& settings() const {
    return settings_;
  }

  const Catalog& catalog() const {
    return catalog_;
  }

  /// True when the catalog differs from the last one.
  bool setCatalog(Catalog catalog);

  void setStatus(std::string text) {
    status_ = std::move(text);
  }

  /// The time where every input series has data, in absolute nanoseconds; nullopt when it is not known.
  /// `display_offset_s` is added to absolute seconds to get the PlotJuggler display axis.
  void setSpan(std::optional<TimeSpan> span, double display_offset_s = 0.0) {
    span_ = span;
    display_offset_s_ = display_offset_s;
  }

  void setOnCreate(std::function<void()> cb) {
    on_create_ = std::move(cb);
  }

  /// Reads the catalog again; returns true when it changed. Runs before a drop is checked against the catalog.
  void setOnRefreshCatalog(std::function<bool()> cb) {
    on_refresh_catalog_ = std::move(cb);
  }

  /// The once-a-second poll; returns true when the panel must be drawn again.
  void setOnPoll(std::function<bool()> cb) {
    on_poll_ = std::move(cb);
  }

  /// The input series or the attitude type changed, so the time span must be read again.
  void setOnInputsChanged(std::function<void()> cb) {
    on_inputs_changed_ = std::move(cb);
  }

 private:
  /// The fields a drop on a widget fills: `fields[0..capacity)`. `index` is the field dropped on, unless `on_group`.
  struct DropTarget {
    FieldRef* fields;
    size_t capacity;
    size_t index;
    bool on_group;
  };

  std::optional<DropTarget> dropTarget(std::string_view widget);
  std::vector<std::string> worldNames() const;
  void inputsChanged();

  Settings settings_;
  Catalog catalog_;
  std::string status_;
  std::function<void()> on_create_;
  std::function<bool()> on_refresh_catalog_;
  std::function<bool()> on_poll_;
  std::function<void()> on_inputs_changed_;
  std::optional<TimeSpan> span_;
  double display_offset_s_ = 0.0;
  std::chrono::steady_clock::time_point last_poll_{};
};

}  // namespace pj_drone::trajectory
