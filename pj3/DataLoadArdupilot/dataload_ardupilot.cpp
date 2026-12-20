// SPDX-License-Identifier: MIT

#include "dataload_ardupilot.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QProgressBar>
#include <QProgressDialog>
#include <QSettings>
#include <QVBoxLayout>
#include <filesystem>
#include <stdexcept>
#include <vector>

#include "ardupilot_info_dialog.h"
#include "pj_drone_core/ardupilot_new/collectors/file_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/message_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/parameter_collector.hpp"
#include "pj_drone_core/ardupilot_new/decode.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"
#include "pj_drone_core/io/mapped_file.hpp"
#include "plot_map_topic_sink.h"
#include "qt_path.h"

namespace ap = pj_drone::ardupilot_new;

const std::vector<const char*>& DataLoadArdupilot::compatibleFileExtensions() const {
  static std::vector<const char*> exts = {"BIN"};
  return exts;
}

bool DataLoadArdupilot::readDataFromFile(PJ::FileLoadInfo* info, PJ::PlotDataMapRef& dest) {
  QSettings pref("DataLoadArdupilot", "settings");
  bool load_files = pref.value("load_files", true).toBool();
  bool official_compat = pref.value("official_compat", false).toBool();

  {
    QDialog dlg;
    dlg.setWindowTitle("ArduPilot Load Settings");
    auto* layout = new QVBoxLayout(&dlg);
    auto* cb_files = new QCheckBox("Load embedded FILE messages (may be slow for large logs)", &dlg);
    auto* cb_official = new QCheckBox(
        "Use official ArduPilot plugin naming format\n"
        "(leading slash and # before instance: ATT/0/Roll \xe2\x86\x92 /ATT/#0/Roll)",
        &dlg);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    cb_files->setChecked(load_files);
    cb_official->setChecked(official_compat);
    layout->addWidget(cb_files);
    layout->addWidget(cb_official);
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (dlg.exec() != QDialog::Accepted) {
      return false;
    }
    load_files = cb_files->isChecked();
    official_compat = cb_official->isChecked();
    pref.setValue("load_files", load_files);
    pref.setValue("official_compat", official_compat);
  }

  const std::filesystem::path log_path = pathFromQString(info->filename);
  pj_drone::io::MappedFile mapped;
  std::string map_error;
  if (!mapped.open(log_path, &map_error)) {
    throw std::runtime_error(
        "ArduPilot: failed to open file: " + info->filename.toStdString() +
        (map_error.empty() ? "" : " (" + map_error + ")"));
  }
  if (mapped.size() == 0) {
    return false;
  }

  QWidget* main_window = QApplication::activeWindow();

  QProgressDialog progress_dialog;
  progress_dialog.setWindowTitle("Loading ArduPilot log");
  progress_dialog.setLabelText("Decoding log file...");
  progress_dialog.setWindowModality(Qt::ApplicationModal);
  progress_dialog.setRange(0, 100);
  progress_dialog.setAutoClose(false);
  progress_dialog.setAutoReset(false);
  progress_dialog.show();

  if (auto* bar = progress_dialog.findChild<QProgressBar*>()) {
    bar->setTextVisible(true);
    bar->setAlignment(Qt::AlignCenter);
  }

  QElapsedTimer parse_timer;  // throttle timer for progress callback
  QElapsedTimer load_timer;   // total load time for Debug tab
  parse_timer.start();
  load_timer.start();

  // Two walks share the progress bar: the prescan reads the log's schemas, instances, GPS time and vehicle (the first
  // half); the decode then writes every sample into the data map, gathering the parameters, messages and, when asked,
  // the embedded files on the way (the second half).
  const auto report = [&](size_t done, size_t of) -> bool {
    if (parse_timer.elapsed() < 50) {
      return true;
    }
    parse_timer.restart();
    progress_dialog.setValue(static_cast<int>(100.0 * done / of));
    QApplication::processEvents();
    return !progress_dialog.wasCanceled();
  };
  const ap::ByteSpan log{mapped.data(), mapped.size()};

  ap::ScanOptions scan_options;
  scan_options.progress = [&](size_t pos, size_t total) { return report(pos, total * 2); };
  const ap::PrescanResult log_info = ap::prescan(log, scan_options);
  if (log_info.status != ap::Status::kOk) {
    return false;  // cancelled: nothing was written yet
  }

  ap::ParameterCollector parameters;
  ap::MessageCollector messages;
  ap::FileCollector files;
  std::vector<ap::Collector*> collectors{&parameters, &messages};
  if (load_files) {
    collectors.push_back(&files);
  }

  PlotMapTopicSink sink(dest, official_compat);
  ap::DecodeOptions options;
  options.hash_instance = official_compat;
  options.use_gps_time = true;
  options.progress = [&](size_t pos, size_t total) { return report(total + pos, total * 2); };

  const ap::DecodeResult decoded = ap::decode(log, log_info, options, sink, collectors);
  if (decoded.status != ap::Status::kOk) {
    dest.clear();  // the sink writes through: partial data may already be in dest
    return false;
  }
  const std::vector<ap::Parameter> log_parameters = parameters.take();
  const std::vector<ap::EmbeddedFile> log_files = files.take();
  // On the clock the samples are on, as the decode chose it.
  const std::vector<ap::LogMessage> log_messages = messages.take(decoded.time_offset_ns);

  ApLoadStats stats;
  stats.load_ms = load_timer.elapsed();
  stats.file_size = static_cast<qint64>(mapped.size());
  stats.total_samples = decoded.samples;
  stats.series_count = decoded.series;

  auto* dlg = new ArdupilotInfoDialog(log_parameters, log_files, log_messages, info->filename, stats, main_window);
  dlg->setWindowTitle(QString("ArduPilot log: %1").arg(QFileInfo(info->filename).fileName()));
  dlg->setAttribute(Qt::WA_DeleteOnClose);
  dlg->restoreSettings();
  dlg->show();

  progress_dialog.setValue(100);
  progress_dialog.close();

  return true;
}
