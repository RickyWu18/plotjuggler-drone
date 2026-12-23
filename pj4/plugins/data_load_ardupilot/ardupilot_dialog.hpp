// SPDX-License-Identifier: MIT

#pragma once

#include <optional>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <string>
#include <string_view>
#include <vector>

#include "log_metadata.hpp"
#include "pj_drone_core/ardupilot/collectors/message_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/mode_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/parameter_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"

namespace ardupilot_detail {

/// Pre-import dialog: shows the log's parameters, messages and embedded files (scanned without decoding the
/// numeric data) and lets the user export them. OK imports the log, Cancel aborts.
class ArdupilotDialog : public PJ::DialogPluginTyped {
 public:
  void setFilePath(const std::string& filepath);

  /// The user's mode-name entries (empty when no file is chosen or it could not be read), looked at before the
  /// built-in tables.
  const pj_drone::ardupilot::ModeOverrides& modeOverrides() const {
    return mode_overrides_;
  }

  /// The user's log-message descriptions; null when no file is chosen or it could not be read, in which case the
  /// built-in descriptions of the log's vehicle are used.
  const pj_drone::ardupilot::LogMetadata* userLogMetadata() const {
    return log_metadata_ ? &*log_metadata_ : nullptr;
  }

  /// The dialog's settings as config JSON, with `filepath` as the log path (the source's, which may be newer than the
  /// dialog's). saveConfig() is this with the dialog's own path.
  std::string configJson(const std::string& filepath) const;

  // --- Dialog protocol ---
  std::string manifest() const override;
  std::string ui_content() const override;
  std::string widget_data() override;
  std::string saveConfig() const override;
  bool loadConfig(std::string_view config_json) override;
  void onAccepted(std::string_view /*json*/) override {}
  void onRejected() override {}

  bool onTextChanged(std::string_view name, std::string_view text) override;
  bool onSelectionChanged(std::string_view name, const std::vector<std::string>& selected) override;
  bool onFileSelected(std::string_view name, std::string_view path) override;
  bool onFolderSelected(std::string_view name, std::string_view path) override;
  bool onClicked(std::string_view name) override;

 private:
  /// An embedded file and the version of it to export.
  struct FileRow {
    pj_drone::ardupilot::EmbeddedFile file;  // only versions that have their head, at least one
    size_t chosen = 0;                       // index into file.versions

    const pj_drone::ardupilot::FileVersion& version() const {
      return file.versions[chosen];
    }
  };

  /// An export waiting for the user to decide what to do about files that already exist in the target folder.
  struct PendingExport {
    std::string dir;
    std::vector<size_t> rows;  // indices into files_
    std::vector<std::string> conflicts;
  };

  FileRow* viewedFile();
  std::vector<pj_drone::ardupilot::ExportItem> exportItems(const std::vector<size_t>& rows) const;
  void runExport(const PendingExport& pending, pj_drone::ardupilot::OverwritePolicy policy);
  void scanFile();
  void refilterParameters();
  void setModeConfig(const std::string& path);
  std::string modeConfigText() const;
  void setLogMetadata(const std::string& path);
  std::string logMetadataText() const;

  std::string filepath_;
  std::string scanned_path_;
  std::string status_;

  std::string mode_config_path_;
  std::string mode_config_error_;  // why mode_config_path_ was not used; empty when it was
  pj_drone::ardupilot::ModeOverrides mode_overrides_;

  std::string log_metadata_path_;
  std::string log_metadata_error_;  // why log_metadata_path_ was not used; empty when it was
  std::optional<pj_drone::ardupilot::LogMetadata> log_metadata_;  // set only when log_metadata_path_ loaded
  pj_drone::ardupilot::VehicleType vehicle_ = pj_drone::ardupilot::VehicleType::kUnknown;  // of the scanned log

  std::vector<pj_drone::ardupilot::Parameter> params_;
  std::vector<FileRow> files_;
  std::vector<pj_drone::ardupilot::LogMessage> messages_;

  std::string filter_text_;
  std::vector<pj_drone::ardupilot::Parameter> visible_params_;  // filtered + sorted by name
  std::vector<std::string> selected_files_;
  std::optional<PendingExport> pending_export_;
};

}  // namespace ardupilot_detail
