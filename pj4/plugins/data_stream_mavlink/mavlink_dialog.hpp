// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <nlohmann/json.hpp>
#include <optional>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <pj_plugins/sdk/widget_data.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mavlink_connect_ui.hpp"  // generated
#include "mavlink_manifest.hpp"    // generated
#include "pj_drone_core/io/serial_ports.hpp"

namespace mavlink_detail {

enum class Mode : int { kUdp = 0, kSerial = 1, kTcp = 2 };  // same numbering PJ3 stored in QSettings

/// Connection settings, shared by the dialog and the source.
struct ConnectionConfig {
  Mode mode = Mode::kUdp;
  int udp_port = 14550;
  std::string tcp_host = "localhost";
  int tcp_port = 5760;
  std::string serial_port;  // short name as listed in the combo (e.g. "COM3")
  int baud = 57600;

  static ConnectionConfig fromJson(std::string_view json) {
    ConnectionConfig c;
    auto cfg = nlohmann::json::parse(json, nullptr, false);
    if (cfg.is_discarded() || !cfg.is_object()) {
      return c;
    }
    const int mode = cfg.value("transport", 0);
    c.mode = (mode == 1) ? Mode::kSerial : (mode == 2) ? Mode::kTcp : Mode::kUdp;
    c.udp_port = cfg.value("udp_port", c.udp_port);
    c.tcp_host = cfg.value("tcp_host", c.tcp_host);
    c.tcp_port = cfg.value("tcp_port", c.tcp_port);
    c.serial_port = cfg.value("serial_port", c.serial_port);
    c.baud = cfg.value("baud", c.baud);
    return c;
  }

  std::string toJson() const {
    return nlohmann::json{
        {"transport", static_cast<int>(mode)}, {"udp_port", udp_port}, {"tcp_host", tcp_host}, {"tcp_port", tcp_port},
        {"serial_port", serial_port},          {"baud", baud}}
        .dump();
  }
};

/// A combo's entries: the value behind each item and the label shown for it.
template <class T>
struct Choices {
  std::vector<T> values;
  std::vector<std::string> labels;

  void add(T value, std::string label) {
    values.push_back(std::move(value));
    labels.push_back(std::move(label));
  }

  bool contains(const T& value) const {
    return std::find(values.begin(), values.end(), value) != values.end();
  }

  int indexOf(const T& value) const {
    const auto it = std::find(values.begin(), values.end(), value);
    return it == values.end() ? 0 : static_cast<int>(it - values.begin());
  }

  std::optional<T> at(int index) const {
    if (index < 0 || static_cast<size_t>(index) >= values.size()) {
      return std::nullopt;
    }
    return values[static_cast<size_t>(index)];
  }
};

/// The ports present, plus a saved one that is not plugged in, marked, so it stays selected.
inline Choices<std::string> portChoices(
    const std::vector<pj_drone::io::SerialPortInfo>& present, const std::string& saved) {
  Choices<std::string> choices;
  for (const auto& port : present) {
    choices.add(port.name, port.name);
  }
  if (!saved.empty() && !choices.contains(saved)) {
    choices.add(saved, saved + " (not found)");
  }
  return choices;
}

/// The standard rates, plus a saved non-standard one inserted in order. Rates above 115200 are common on MAVLink
/// radios and USB links.
inline Choices<int> baudChoices(int saved) {
  std::vector<int> rates = {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
  if (std::find(rates.begin(), rates.end(), saved) == rates.end()) {
    rates.insert(std::upper_bound(rates.begin(), rates.end(), saved), saved);
  }
  Choices<int> choices;
  for (int rate : rates) {
    choices.add(rate, std::to_string(rate));
  }
  return choices;
}

/// Connection dialog: transport choice (UDP / TCP / Serial) and its settings.
class MavlinkDialog : public PJ::DialogPluginTyped {
 public:
  MavlinkDialog() {
    refreshPorts();
  }

  std::string manifest() const override {
    return kMavlinkManifest;
  }

  std::string ui_content() const override {
    return kMavlinkConnectUi;
  }

  std::string widget_data() override {
    PJ::WidgetData wd;

    wd.setChecked("radioUdp", cfg_.mode == Mode::kUdp);
    wd.setChecked("radioTcp", cfg_.mode == Mode::kTcp);
    wd.setChecked("radioSerial", cfg_.mode == Mode::kSerial);
    wd.setVisible("udpGroup", cfg_.mode == Mode::kUdp);
    wd.setVisible("tcpGroup", cfg_.mode == Mode::kTcp);
    wd.setVisible("serialGroup", cfg_.mode == Mode::kSerial);

    wd.setValue("portSpin", cfg_.udp_port);
    wd.setText("tcpHostEdit", cfg_.tcp_host);
    wd.setValue("tcpPortSpin", cfg_.tcp_port);

    wd.setItems("portCombo", port_choices_.labels);
    wd.setCurrentIndex("portCombo", port_choices_.indexOf(cfg_.serial_port));
    wd.setItems("baudCombo", baud_choices_.labels);
    wd.setCurrentIndex("baudCombo", baud_choices_.indexOf(cfg_.baud));
    return wd.toJson();
  }

  bool onToggled(std::string_view name, bool checked) override {
    if (!checked) {
      return false;
    }
    if (name == "radioUdp") {
      cfg_.mode = Mode::kUdp;
    } else if (name == "radioTcp") {
      cfg_.mode = Mode::kTcp;
    } else if (name == "radioSerial") {
      cfg_.mode = Mode::kSerial;
    } else {
      return false;
    }
    return true;
  }

  bool onTextChanged(std::string_view name, std::string_view text) override {
    if (name == "tcpHostEdit") {
      cfg_.tcp_host = std::string(text);
    }
    return false;
  }

  bool onValueChanged(std::string_view name, int value) override {
    if (name == "portSpin") {
      cfg_.udp_port = value;
    } else if (name == "tcpPortSpin") {
      cfg_.tcp_port = value;
    }
    return false;
  }

  bool onIndexChanged(std::string_view name, int index) override {
    if (name == "portCombo") {
      if (auto port = port_choices_.at(index)) {
        cfg_.serial_port = std::move(*port);
      }
    } else if (name == "baudCombo") {
      if (auto baud = baud_choices_.at(index)) {
        cfg_.baud = *baud;
      }
    }
    return false;
  }

  bool onClicked(std::string_view name) override {
    if (name == "refreshBtn") {
      refreshPorts();
      return true;
    }
    return false;
  }

  void onAccepted(std::string_view /*json*/) override {}
  void onRejected() override {}

  std::string saveConfig() const override {
    return cfg_.toJson();
  }

  bool loadConfig(std::string_view config_json) override {
    cfg_ = ConnectionConfig::fromJson(config_json);
    baud_choices_ = baudChoices(cfg_.baud);
    refreshPorts();
    return true;
  }

 private:
  // Never replaces a saved port: a layout restored before its device is plugged in keeps the name, so onStart()
  // reports "not found" instead of opening whatever device is listed first.
  void refreshPorts() {
    const auto present = pj_drone::io::availableSerialPorts();
    if (cfg_.serial_port.empty() && !present.empty()) {
      cfg_.serial_port = present.front().name;
    }
    port_choices_ = portChoices(present, cfg_.serial_port);
  }

  ConnectionConfig cfg_;
  // Rebuilt only when the options change (config loaded, ports refreshed), so an index always maps to what the user
  // sees, and an off-list value stays listed after the user picks another one.
  Choices<std::string> port_choices_;
  Choices<int> baud_choices_ = baudChoices(cfg_.baud);
};

}  // namespace mavlink_detail
