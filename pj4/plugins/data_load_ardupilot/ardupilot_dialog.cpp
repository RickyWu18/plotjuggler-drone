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

std::string versionInfo(const std::string& name, const ap::FileVersion& version) {
  const char* status = ap::isSafeExportName(name) ? "OK" : "Cannot export (unsafe file name)";
  return "File: " + name + "\nStatus: " + status + "\nSize: " + std::to_string(version.size) +
         " bytes\nSHA-256: " + version.sha256;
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
  file_rows.reserve(files_.size());
  bool any_exportable = false;
  bool selected_exportable = false;
  for (size_t i = 0; i < files_.size(); i++) {
    const ap::EmbeddedFile& file = files_[i].file;
    const bool exportable = ap::isSafeExportName(file.name);
    any_exportable |= exportable;
    selected_exportable |= exportable && contains(selected_files_, file.name);
    const uint64_t number = files_[i].chosen + 1;
    const uint64_t size = files_[i].version().size;
    file_rows.push_back(
        {file.name,
         {number, std::to_string(number) + "/" + std::to_string(file.versions.size())},
         {size, std::to_string(size) + " bytes"},
         exportable ? "OK" : "Cannot export"});
    wd.setCellTooltip("tableFiles", static_cast<int>(i), 3, exportable ? "" : "unsafe file name");
  }
  wd.setTableHeaders("tableFiles", {"Filename", "Version", "Size", "Status"});
  wd.setTableRows("tableFiles", file_rows);
  wd.setSelectedItems("tableFiles", selected_files_);
  wd.setFolderPicker("btnExportSelected", "Export Selected...", "Select Export Folder");
  wd.setFolderPicker("btnExportAll", "Export All...", "Select Export Folder");
  const bool deciding = pending_export_.has_value();
  wd.setEnabled("btnExportSelected", selected_exportable && !deciding);
  wd.setEnabled("btnExportAll", any_exportable && !deciding);

  const FileRow* viewed = viewedFile();
  wd.setVisible("groupVersion", viewed != nullptr);
  if (viewed != nullptr) {
    const size_t count = viewed->file.versions.size();
    wd.setLabel("labelVersionInfo", versionInfo(viewed->file.name, viewed->version()));
    wd.setLabel("labelVersionNumber", std::to_string(viewed->chosen + 1) + "/" + std::to_string(count));
    wd.setEnabled("btnVersionPrevious", viewed->chosen > 0);
    wd.setEnabled("btnVersionNext", viewed->chosen + 1 < count);
  }

  wd.setVisible("groupConflict", deciding);
  if (deciding) {
    const std::vector<std::string>& conflicts = pending_export_->conflicts;
    std::string text;
    constexpr size_t kShown = 8;
    for (size_t i = 0; i < conflicts.size() && i < kShown; i++) {
      text += (text.empty() ? "" : "\n") + conflicts[i];
    }
    if (conflicts.size() > kShown) {
      text += "\n... and " + std::to_string(conflicts.size() - kShown) + " more";
    }
    text += "\n\n" + std::to_string(conflicts.size()) + " file(s) already exist in:\n" + pending_export_->dir;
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
  PendingExport pending{std::string(path), {}, {}};
  for (size_t i = 0; i < files_.size(); i++) {
    const std::string& file_name = files_[i].file.name;
    if ((all || contains(selected_files_, file_name)) && ap::isSafeExportName(file_name)) {
      pending.rows.push_back(i);
    }
  }
  if (pending.rows.empty()) {
    return false;
  }

  pending.conflicts = ap::findExportConflicts(exportItems(pending.rows), pj_drone::io::pathFromUtf8(pending.dir));
  status_.clear();
  if (pending.conflicts.empty()) {
    pending_export_.reset();
    runExport(pending, ap::OverwritePolicy::kOverwrite);  // nothing to overwrite, so the policy does not matter
  } else {
    pending_export_ = std::move(pending);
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
  if (name == "btnVersionPrevious") {
    FileRow* viewed = viewedFile();
    if (viewed == nullptr || viewed->chosen == 0) {
      return false;
    }
    viewed->chosen--;
    return true;
  }
  if (name == "btnVersionNext") {
    FileRow* viewed = viewedFile();
    if (viewed == nullptr || viewed->chosen + 1 == viewed->file.versions.size()) {
      return false;
    }
    viewed->chosen++;
    return true;
  }
  if (!pending_export_) {
    return false;
  }
  if (name == "btnConflictOverwrite") {
    runExport(*std::exchange(pending_export_, std::nullopt), ap::OverwritePolicy::kOverwrite);
  } else if (name == "btnConflictSkip") {
    runExport(*std::exchange(pending_export_, std::nullopt), ap::OverwritePolicy::kSkipExisting);
  } else if (name == "btnConflictCancel") {
    pending_export_.reset();
    status_ = "Export cancelled.";
  } else {
    return false;
  }
  return true;
}

/// The file shown in the version panel: the only selected one, unless an export is waiting. Null if there is none.
ArdupilotDialog::FileRow* ArdupilotDialog::viewedFile() {
  if (selected_files_.size() != 1 || pending_export_) {
    return nullptr;
  }
  const auto it = std::find_if(
      files_.begin(), files_.end(), [this](const FileRow& row) { return row.file.name == selected_files_.front(); });
  return it == files_.end() ? nullptr : &*it;
}

/// The chosen versions of `rows`; they point into files_, so use them right away.
std::vector<ap::ExportItem> ArdupilotDialog::exportItems(const std::vector<size_t>& rows) const {
  std::vector<ap::ExportItem> items;
  items.reserve(rows.size());
  for (const size_t row : rows) {
    items.push_back({files_[row].file.name, &files_[row].version()});
  }
  return items;
}

void ArdupilotDialog::runExport(const PendingExport& pending, ap::OverwritePolicy policy) {
  selected_files_.clear();  // hides the version panel; a click on the same row then counts as a new selection

  const auto result = ap::exportEmbeddedFiles(
      pj_drone::io::pathFromUtf8(filepath_), exportItems(pending.rows), pj_drone::io::pathFromUtf8(pending.dir),
      policy);
  status_ = "Exported " + std::to_string(result.exported) + " file(s) to:\n" + pending.dir;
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
  files_.clear();
  messages_.clear();
  selected_files_.clear();
  pending_export_.reset();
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
  for (ap::EmbeddedFile& embedded : files.take()) {
    std::erase_if(embedded.versions, [](const ap::FileVersion& v) { return !v.hasHead(); });
    if (const auto chosen = ap::defaultVersion(embedded)) {
      files_.push_back({std::move(embedded), *chosen});
    }
  }
  messages_ = messages.take();
  vehicle_ = vehicle.info().type;
  refilterParameters();
}

}  // namespace ardupilot_detail
