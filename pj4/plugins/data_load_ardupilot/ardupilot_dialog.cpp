// SPDX-License-Identifier: MIT

#include "ardupilot_dialog.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <pj_plugins/sdk/widget_data.hpp>
#include <utility>

#include "ardupilot_info_ui.hpp"   // generated
#include "ardupilot_manifest.hpp"  // generated
#include "mode_overrides.hpp"
#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot/tools/parameter_tools.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"
#include "pj_drone_core/io/mapped_file.hpp"
#include "pj_drone_core/io/utf8_path.hpp"

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot;

namespace {

std::string versionInfo(const ap::ExportItem& item) {
  const char* status = ap::isSafeExportName(item.name) ? "OK" : "Cannot export (unsafe file name)";
  return "File: " + item.name + "\nStatus: " + status + "\nSize: " + std::to_string(item.version->dataSize()) +
         " bytes\nSHA-256: " + item.version->sha256;
}

bool contains(const std::vector<std::string>& names, const std::string& name) {
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

void ArdupilotDialog::setFilePath(const std::string& filepath) {
  filepath_ = filepath;
  if (filepath_ != scanned_path_) {
    scanFile();
  }
}

std::string ArdupilotDialog::manifest() const {
  return kArdupilotManifest;
}

std::string ArdupilotDialog::ui_content() const {
  return kArdupilotInfoUi;
}

std::string ArdupilotDialog::saveConfig() const {
  return configJson(filepath_);
}

std::string ArdupilotDialog::configJson(const std::string& filepath) const {
  return nlohmann::json{
      {"filepath", filepath}, {"mode_config", mode_config_path_}, {"log_metadata", log_metadata_path_}}
      .dump();
}

bool ArdupilotDialog::loadConfig(std::string_view config_json) {
  auto cfg = nlohmann::json::parse(config_json, nullptr, false);
  if (cfg.is_discarded()) {
    return false;
  }
  setModeConfig(cfg.value("mode_config", std::string{}));
  setLogMetadata(cfg.value("log_metadata", std::string{}));
  setFilePath(cfg.value("filepath", std::string{}));
  return true;
}

std::string ArdupilotDialog::widget_data() {
  PJ::WidgetData wd;

  // Parameters tab: only the rows accepted by the search filter.
  std::vector<std::vector<std::string>> param_rows;
  param_rows.reserve(visible_params_.size());
  for (const auto& p : visible_params_) {
    param_rows.push_back({p.name, ap::formatParamValue(p.value)});
  }
  wd.setTableHeaders("tableParams", {"Parameter", "Value"});
  wd.setTableRows("tableParams", param_rows);
  wd.setSaveFilePicker("btnExport", "Export Params...", "Parameter files (*.param)", "Export Parameters");

  // Messages tab
  std::vector<std::vector<std::string>> msg_rows;
  msg_rows.reserve(messages_.size());
  for (const auto& m : messages_) {
    msg_rows.push_back({m.formatTime(), m.message});
  }
  wd.setTableHeaders("tableMsgs", {"Timestamp (s)", "Message"});
  wd.setTableRows("tableMsgs", msg_rows);

  // Embedded Files tab
  std::vector<std::vector<PJ::TableItem>> file_rows;
  file_rows.reserve(file_choices_.size());
  bool any_exportable = false;
  bool selected_exportable = false;
  for (size_t i = 0; i < files_.size(); i++) {
    const bool exportable = ap::isSafeExportName(files_[i].name);
    any_exportable |= exportable;
    selected_exportable |= exportable && contains(selected_files_, files_[i].name);
    const uint64_t number = versionIndex(i) + 1;
    const uint64_t size = file_choices_[i].version->dataSize();
    file_rows.push_back(
        {files_[i].name,
         {number, std::to_string(number) + "/" + std::to_string(files_[i].versions.size())},
         {size, std::to_string(size) + " bytes"},
         exportable ? "OK" : "Cannot export"});
    wd.setCellTooltip("tableFiles", static_cast<int>(i), 3, exportable ? "" : "unsafe file name");
  }
  wd.setTableHeaders("tableFiles", {"Filename", "Version", "Size", "Status"});
  wd.setTableRows("tableFiles", file_rows);
  wd.setSelectedItems("tableFiles", selected_files_);
  wd.setFolderPicker("btnExportSelected", "Export Selected...", "Select Export Folder");
  wd.setFolderPicker("btnExportAll", "Export All...", "Select Export Folder");
  const bool deciding = !pending_names_.empty();
  wd.setEnabled("btnExportSelected", selected_exportable && !deciding);
  wd.setEnabled("btnExportAll", any_exportable && !deciding);

  const std::optional<size_t> viewed = viewedFile();
  wd.setVisible("groupVersion", viewed.has_value());
  if (viewed) {
    const ap::EmbeddedFile& file = files_[*viewed];
    const size_t index = versionIndex(*viewed);
    wd.setLabel("labelVersionInfo", versionInfo(file_choices_[*viewed]));
    wd.setLabel("labelVersionNumber", std::to_string(index + 1) + "/" + std::to_string(file.versions.size()));
    wd.setEnabled("btnVersionPrevious", index > 0);
    wd.setEnabled("btnVersionNext", index + 1 < file.versions.size());
  }

  wd.setVisible("groupConflict", deciding);
  if (deciding) {
    std::string text;
    constexpr size_t kShown = 8;
    for (size_t i = 0; i < pending_conflicts_.size() && i < kShown; i++) {
      text += (text.empty() ? "" : "\n") + pending_conflicts_[i];
    }
    if (pending_conflicts_.size() > kShown) {
      text += "\n... and " + std::to_string(pending_conflicts_.size() - kShown) + " more";
    }
    text += "\n\n" + std::to_string(pending_conflicts_.size()) + " file(s) already exist in:\n" + pending_dir_;
    wd.setLabel("labelConflict", text);
  }

  wd.setFilePicker(
      "btnModeConfig", "Choose...",
      "Mode names (*.json *.xml);;JSON files (*.json);;MAVLink XML (*.xml);;All files (*)", "Mode names file");
  wd.setLabel("labelModeConfig", modeConfigText());
  wd.setLabel("labelModeFile", mode_config_path_.empty() ? std::string("No file selected") : mode_config_path_);
  wd.setEnabled("btnModeConfigClear", !mode_config_path_.empty());

  wd.setFilePicker(
      "btnLogMetadata", "Choose...",
      "Log messages (*.json *.xml);;JSON files (*.json);;XML files (*.xml);;All files (*)", "Log messages file");
  wd.setLabel(
      "labelLogMetadataFile", log_metadata_path_.empty() ? std::string("No file selected") : log_metadata_path_);
  wd.setLabel("labelLogMetadata", logMetadataText());
  wd.setEnabled("btnLogMetadataClear", !log_metadata_path_.empty());

  wd.setLabel("labelStatus", status_);
  return wd.toJson();
}

bool ArdupilotDialog::onTextChanged(std::string_view name, std::string_view text) {
  if (name != "searchEdit") {
    return false;
  }
  filter_text_ = std::string(text);
  refilterParameters();
  return true;
}

bool ArdupilotDialog::onSelectionChanged(std::string_view name, const std::vector<std::string>& selected) {
  if (name != "tableFiles") {
    return false;
  }
  selected_files_ = selected;
  return true;
}

bool ArdupilotDialog::onFileSelected(std::string_view name, std::string_view path) {
  if (name == "btnModeConfig") {
    setModeConfig(std::string(path));
    return true;
  }
  if (name == "btnLogMetadata") {
    setLogMetadata(std::string(path));
    return true;
  }
  if (name != "btnExport") {
    return false;
  }
  // The save picker does not append the filter's extension, so add ".param" when missing.
  std::string out_path(path);
  auto fs_path = pj_drone::io::pathFromUtf8(out_path);
  std::string ext = fs_path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
  if (ext != ".param") {
    out_path += ".param";
    fs_path = pj_drone::io::pathFromUtf8(out_path);
  }
  // Only the rows currently shown (search filter applied) are exported.
  if (ap::writeParamFile(fs_path, visible_params_)) {
    status_ = "Exported " + std::to_string(visible_params_.size()) + " parameter(s) to:\n" + out_path;
  } else {
    status_ = "Export Failed: could not open file for writing:\n" + out_path;
  }
  return true;
}

bool ArdupilotDialog::onFolderSelected(std::string_view name, std::string_view path) {
  const bool all = name == "btnExportAll";
  if (!all && name != "btnExportSelected") {
    return false;
  }
  // Files flagged "Cannot export" are already explained in the table; skip them instead of re-reporting.
  std::vector<std::string> names;
  for (const auto& choice : file_choices_) {
    if ((all || contains(selected_files_, choice.name)) && ap::isSafeExportName(choice.name)) {
      names.push_back(choice.name);
    }
  }
  if (names.empty()) {
    return false;
  }

  clearPendingExport();
  pending_dir_ = std::string(path);
  pending_names_ = std::move(names);
  pending_conflicts_ = ap::findExportConflicts(pending_names_, pj_drone::io::pathFromUtf8(pending_dir_));
  status_.clear();
  if (pending_conflicts_.empty()) {
    runPendingExport(ap::OverwritePolicy::kOverwrite);  // nothing to overwrite, so the policy does not matter
  }
  return true;
}

bool ArdupilotDialog::onClicked(std::string_view name) {
  if (name == "btnModeConfigClear") {
    setModeConfig({});
    return true;
  }
  if (name == "btnLogMetadataClear") {
    setLogMetadata({});
    return true;
  }
  if (const auto viewed = viewedFile()) {
    const std::vector<ap::FileVersion>& versions = files_[*viewed].versions;
    const size_t index = versionIndex(*viewed);
    if (name == "btnVersionPrevious" && index > 0) {
      file_choices_[*viewed].version = &versions[index - 1];
    } else if (name == "btnVersionNext" && index + 1 < versions.size()) {
      file_choices_[*viewed].version = &versions[index + 1];
    } else {
      return false;
    }
    return true;
  }
  if (pending_names_.empty()) {
    return false;
  }
  if (name == "btnConflictOverwrite") {
    runPendingExport(ap::OverwritePolicy::kOverwrite);
  } else if (name == "btnConflictSkip") {
    runPendingExport(ap::OverwritePolicy::kSkipExisting);
  } else if (name == "btnConflictCancel") {
    clearPendingExport();
    status_ = "Export cancelled.";
  } else {
    return false;
  }
  return true;
}

/// Index into files_ of the file shown in the version panel: the only selected one, unless an export is waiting.
std::optional<size_t> ArdupilotDialog::viewedFile() const {
  if (selected_files_.size() != 1 || !pending_names_.empty()) {
    return std::nullopt;
  }
  for (size_t i = 0; i < files_.size(); i++) {
    if (files_[i].name == selected_files_.front()) {
      return i;
    }
  }
  return std::nullopt;
}

/// Position of the chosen version in the file's versions.
size_t ArdupilotDialog::versionIndex(size_t file) const {
  return static_cast<size_t>(file_choices_[file].version - files_[file].versions.data());
}

void ArdupilotDialog::clearPendingExport() {
  pending_names_.clear();
  pending_conflicts_.clear();
  pending_dir_.clear();
}

void ArdupilotDialog::runPendingExport(ap::OverwritePolicy policy) {
  std::vector<ap::ExportItem> to_export;
  for (const auto& choice : file_choices_) {
    if (contains(pending_names_, choice.name)) {
      to_export.push_back(choice);
    }
  }
  const std::string dir = pending_dir_;
  clearPendingExport();
  selected_files_.clear();  // hides the version panel; a click on the same row then counts as a new selection

  const auto result = ap::exportEmbeddedFiles(
      pj_drone::io::pathFromUtf8(filepath_), to_export, pj_drone::io::pathFromUtf8(dir), policy);
  status_ = "Exported " + std::to_string(result.exported) + " file(s) to:\n" + dir;
  if (!result.skipped.empty()) {
    status_ += "\n\nSkipped (already exist):";
    for (const auto& skipped : result.skipped) {
      status_ += "\n" + skipped;
    }
  }
  if (!result.failed.empty()) {
    status_ += "\n\nFailed:";
    for (const auto& failed : result.failed) {
      status_ += "\n" + failed.name + " - " + failed.reason;
    }
  }
}

void ArdupilotDialog::setModeConfig(const std::string& path) {
  mode_config_path_ = path;
  mode_config_error_.clear();
  mode_overrides_.clear();
  if (path.empty()) {
    return;
  }
  // A file that cannot be used is reported in the dialog and the import falls back to the built-in tables.
  auto result = loadModeOverrides(pj_drone::io::pathFromUtf8(path));
  mode_config_error_ = std::move(result.error);
  mode_overrides_ = std::move(result.overrides);
}

std::string ArdupilotDialog::modeConfigText() const {
  if (mode_config_path_.empty()) {
    return "Built-in tables only";
  }
  if (!mode_config_error_.empty()) {
    return "Not used (" + mode_config_error_ + "), built-in tables only";
  }
  return std::to_string(mode_overrides_.size()) + " entr" + (mode_overrides_.size() == 1 ? "y" : "ies") + " loaded";
}

void ArdupilotDialog::setLogMetadata(const std::string& path) {
  log_metadata_path_ = path;
  log_metadata_error_.clear();
  log_metadata_.reset();
  if (path.empty()) {
    return;
  }
  // A file that cannot be used is reported in the dialog and the import falls back to the built-in descriptions.
  auto result = loadLogMetadata(pj_drone::io::pathFromUtf8(path));
  if (result.error.empty()) {
    log_metadata_ = std::move(result.metadata);
  } else {
    log_metadata_error_ = std::move(result.error);
  }
}

std::string ArdupilotDialog::logMetadataText() const {
  const auto commit = [](const ap::LogMetadata& metadata) {
    return metadata.git_sha.empty() ? std::string() : "\nDescription built from " + metadata.git_sha.substr(0, 8);
  };
  if (!log_metadata_error_.empty()) {
    return "Not used (" + log_metadata_error_ + "), built-in descriptions only";
  }
  // Must match the choice the import will make.
  const ap::LogMetadata* used = ap::chooseLogMetadata(userLogMetadata(), vehicle_);
  if (used != nullptr && used == userLogMetadata()) {
    return std::to_string(used->messages.size()) + " message(s) loaded" + commit(*used);
  }
  if (used != nullptr) {
    return std::string("Built-in descriptions for ") + ap::vehicleName(vehicle_) + commit(*used);
  }
  return filepath_.empty()
             ? "Built-in descriptions, chosen by the vehicle of the log"
             : std::string("No built-in descriptions for this log's vehicle (") + ap::vehicleName(vehicle_) + ")";
}

void ArdupilotDialog::refilterParameters() {
  visible_params_ = ap::filterParameters(params_, filter_text_);
}

void ArdupilotDialog::scanFile() {
  scanned_path_ = filepath_;
  params_.clear();
  file_choices_.clear();
  files_.clear();
  messages_.clear();
  selected_files_.clear();
  clearPendingExport();
  status_.clear();
  vehicle_ = ap::VehicleType::kUnknown;

  if (filepath_.empty()) {
    refilterParameters();
    return;
  }

  pj_drone::io::MappedFile file;
  std::string error;
  if (!file.open(pj_drone::io::pathFromUtf8(filepath_), &error)) {
    status_ = "ArduPilot: " + error + ": " + filepath_;
    refilterParameters();
    return;
  }

  // A plain walk, not a decode: the tabs need no samples.
  ap::ParameterCollector params;
  ap::FileCollector files;
  ap::MessageCollector messages;
  ap::VehicleCollector vehicle;
  ap::walk({file.data(), file.size()}, {&params, &files, &messages, &vehicle});
  params_ = params.take();
  files_ = files.take();
  for (ap::EmbeddedFile& embedded : files_) {
    std::erase_if(embedded.versions, [](const ap::FileVersion& v) { return v.status != ap::FileStatus::kOk; });
  }
  std::erase_if(files_, [](const ap::EmbeddedFile& f) { return f.versions.empty(); });
  for (const ap::EmbeddedFile& embedded : files_) {
    file_choices_.push_back({embedded.name, ap::defaultVersion(embedded)});
  }
  messages_ = messages.take();
  vehicle_ = vehicle.info().type;
  refilterParameters();
}

}  // namespace ardupilot_detail
