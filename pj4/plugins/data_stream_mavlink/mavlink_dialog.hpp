// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <nlohmann/json.hpp>
#include <optional>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <pj_plugins/sdk/widget_data.hpp>
#include <string>
#include <string_view>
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

    // A saved port that is not plugged in stays selected, marked, instead of being replaced by the first one.
    shown_ports_.clear();
    for (const auto& p : ports_) {
      shown_ports_.push_back(p.name);
    }
    std::vector<std::string> port_items = shown_ports_;
    if (!cfg_.serial_port.empty() &&
        std::find(shown_ports_.begin(), shown_ports_.end(), cfg_.serial_port) == shown_ports_.end()) {
      shown_ports_.push_back(cfg_.serial_port);
      port_items.push_back(cfg_.serial_port + " (not found)");
    }
    const auto port_it = std::find(shown_ports_.begin(), shown_ports_.end(), cfg_.serial_port);
    wd.setItems("portCombo", port_items);
    wd.setCurrentIndex(
        "portCombo", port_it == shown_ports_.end() ? 0 : static_cast<int>(port_it - shown_ports_.begin()));

    // A configured rate missing from the standard list is shown, in order, rather than displayed as the first one.
    shown_bauds_ = standardBaudRates();
    if (std::find(shown_bauds_.begin(), shown_bauds_.end(), cfg_.baud) == shown_bauds_.end()) {
      shown_bauds_.insert(std::upper_bound(shown_bauds_.begin(), shown_bauds_.end(), cfg_.baud), cfg_.baud);
    }
    std::vector<std::string> baud_items;
    for (int b : shown_bauds_) {
      baud_items.push_back(std::to_string(b));
    }
    const auto baud_it = std::find(shown_bauds_.begin(), shown_bauds_.end(), cfg_.baud);
    wd.setItems("baudCombo", baud_items);
    wd.setCurrentIndex("baudCombo", static_cast<int>(baud_it - shown_bauds_.begin()));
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
      if (index >= 0 && static_cast<size_t>(index) < shown_ports_.size()) {
        cfg_.serial_port = shown_ports_[static_cast<size_t>(index)];
      }
    } else if (name == "baudCombo") {
      if (index >= 0 && static_cast<size_t>(index) < shown_bauds_.size()) {
        cfg_.baud = shown_bauds_[static_cast<size_t>(index)];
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
    refreshPorts();
    return true;
  }

 private:
  // Sorted ascending. Rates above 115200 are common on MAVLink radios and USB links.
  static const std::vector<int>& standardBaudRates() {
    static const std::vector<int> kBauds = {1200,  2400,   4800,   9600,   19200, 38400,
                                            57600, 115200, 230400, 460800, 921600};
    return kBauds;
  }

  // Never replaces a saved port: a layout restored before its device is plugged in keeps the name, so onStart()
  // reports "not found" instead of opening whatever device is listed first.
  void refreshPorts() {
    ports_ = pj_drone::io::availableSerialPorts();
    if (cfg_.serial_port.empty() && !ports_.empty()) {
      cfg_.serial_port = ports_.front().name;
    }
  }

  ConnectionConfig cfg_;
  std::vector<pj_drone::io::SerialPortInfo> ports_;
  // The values behind the combos' items as last sent by widget_data(), so an index maps to what the user saw.
  std::vector<std::string> shown_ports_;
  std::vector<int> shown_bauds_;
};

/// The serial port currently present under `name` (the short name shown in the combo).
inline std::optional<pj_drone::io::SerialPortInfo> findSerialPort(const std::string& name) {
  for (auto& p : pj_drone::io::availableSerialPorts()) {
    if (p.name == name) {
      return p;
    }
  }
  return std::nullopt;
}

}  // namespace mavlink_detail
