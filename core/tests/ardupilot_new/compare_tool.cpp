// SPDX-License-Identifier: MIT

// pj_drone_ardupilot_compare <log.BIN> [reordered.BIN | --speed | --dump | --digest]: times the old Parser and the new
// prescan + decode on one log, then checks that they deliver the same thing. Exit code 1 when they differ. --digest
// prints a digest of the new core's output alone, to diff two builds of it.
//
// The old Parser fixes a message's units and scales at its first row, so it misses a UNIT / MULT / FMTU row that comes
// later in the log; the new prescan does not. For a log where that happens, give a second file with the same packets
// but every FMT / UNIT / MULT / FMTU row moved to the front: the old Parser is exact on it, and the new core must
// deliver the same thing on both files (its result may not depend on where the metadata sits).

#include <chrono>
#include <cstdio>
#include <string>

#include "compare_support.hpp"
#include "pj_drone_core/io/mapped_file.hpp"

namespace {

namespace old_ap = pj_drone::ardupilot;
namespace new_ap = pj_drone::ardupilot_new;
using Clock = std::chrono::steady_clock;

class OldNullSink : public old_ap::SampleSink {
 public:
  size_t declareGroup(const std::string&, const std::vector<old_ap::FieldSpec>&) override {
    return groups_++;
  }
  bool append(size_t, int64_t, const old_ap::SampleValue*, size_t) override {
    return true;
  }

 private:
  size_t groups_ = 0;
};

class NewNullSink : public new_ap::TopicSink {
 public:
  size_t declareTopic(const new_ap::TopicDecl&) override {
    return topics_++;
  }
  bool append(size_t, int64_t, const new_ap::SampleValue*, size_t) override {
    return true;
  }

 private:
  size_t topics_ = 0;
};

double secondsSince(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

void report(const char* what, double seconds, size_t bytes) {
  std::printf("%-28s %8.3f s  %8.1f MB/s\n", what, seconds, static_cast<double>(bytes) / 1e6 / seconds);
}

}  // namespace

/// Prints every row of every topic as the new core decodes it: "topic ts=<ns> v0 v1 ...". For small logs.
class PrintSink : public new_ap::TopicSink {
 public:
  size_t declareTopic(const new_ap::TopicDecl& topic) override {
    names_.push_back(topic.name);
    for (const auto& field : topic.fields) {
      std::printf("  field %s/%s unit=\"%s\"\n", topic.name.c_str(), field.name.c_str(), field.unit.c_str());
    }
    return names_.size() - 1;
  }
  bool append(size_t topic, int64_t timestamp_ns, const new_ap::SampleValue* values, size_t count) override {
    std::printf("%s %s\n", names_[topic].c_str(), compare_support::rowText(timestamp_ns, values, count).c_str());
    return true;
  }

 private:
  std::vector<std::string> names_;
};

/// Prints a digest of everything the new core delivers (decode for each host option, a walk with every collector,
/// and the prescan summary), one line per item, so two builds of the new core can be compared with a plain diff.
void printDigest(const uint8_t* data, size_t size) {
  const new_ap::PrescanResult info = new_ap::prescan({data, size});
  std::printf(
      "prescan status=%d vehicle=%s gps_offset=%lld packets=%llu skipped=%llu conflicts=%u fmt_errors=%u\n",
      static_cast<int>(info.status), new_ap::vehicleName(info.vehicle.type),
      static_cast<long long>(info.gps_offset_ns.value_or(-1)), static_cast<unsigned long long>(info.rows),
      static_cast<unsigned long long>(info.skipped_bytes), info.fmt_conflicts, info.fmt_errors);

  for (const bool gps_time : {false, true}) {
    for (const bool hash_instance : {false, true}) {
      for (const auto& [name, d] : compare_support::digestNew(data, size, hash_instance, gps_time)) {
        std::printf(
            "decode gps=%d hash=%d %s rows=%llu hash=%016llx desc=\"%s\"\n", gps_time, hash_instance, name.c_str(),
            static_cast<unsigned long long>(d.rows), static_cast<unsigned long long>(d.hash),
            d.message_description.c_str());
        for (const std::string& field : d.fields) {
          std::printf("  field %s\n", field.c_str());
        }
      }
    }
  }

  for (const bool gps_time : {false, true}) {
    const compare_support::Collected r = compare_support::collectAll(data, size, gps_time);
    std::printf(
        "collect gps=%d status=%d vehicle=%s gps_offset=%lld\n", gps_time, static_cast<int>(r.status),
        new_ap::vehicleName(r.vehicle.type), static_cast<long long>(r.gps_offset_ns.value_or(-1)));
    uint64_t hash = 14695981039346656037ULL;
    for (const auto& p : r.parameters) {
      compare_support::mix(hash, p.name.data(), p.name.size());
      compare_support::mix(hash, &p.value, sizeof(p.value));
    }
    std::printf("  parameters %zu %016llx\n", r.parameters.size(), static_cast<unsigned long long>(hash));
    hash = 14695981039346656037ULL;
    for (const auto& m : r.messages) {
      compare_support::mix(hash, &m.timestamp_ns, sizeof(m.timestamp_ns));
      compare_support::mix(hash, m.message.data(), m.message.size());
      compare_support::mix(hash, &m.severity, sizeof(m.severity));
    }
    std::printf("  messages %zu %016llx\n", r.messages.size(), static_cast<unsigned long long>(hash));
    hash = 14695981039346656037ULL;
    for (const auto& a : r.arm_changes) {
      compare_support::mix(hash, &a.timestamp_ns, sizeof(a.timestamp_ns));
      const int64_t fields[] = {a.armed, a.checks, a.forced, a.method};
      compare_support::mix(hash, fields, sizeof(fields));
    }
    std::printf("  arm %zu %016llx\n", r.arm_changes.size(), static_cast<unsigned long long>(hash));
    hash = 14695981039346656037ULL;
    for (const auto& m : r.mode_changes) {
      compare_support::mix(hash, &m.timestamp_ns, sizeof(m.timestamp_ns));
      const int64_t fields[] = {m.mode, m.reason};
      compare_support::mix(hash, fields, sizeof(fields));
      compare_support::mix(hash, m.name.data(), m.name.size());
    }
    std::printf("  modes %zu %016llx\n", r.mode_changes.size(), static_cast<unsigned long long>(hash));
    for (const auto& f : r.files) {
      std::printf(
          "  file %s size=%llu gaps=%llu overlaps=%llu sha256=%s\n", f.name.c_str(),
          static_cast<unsigned long long>(f.size), static_cast<unsigned long long>(f.gap_bytes),
          static_cast<unsigned long long>(f.overlap_bytes), f.sha256.c_str());
    }
  }
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <log.BIN> [reordered.BIN]\n", argv[0]);
    return 2;
  }
  pj_drone::io::MappedFile file;
  std::string error;
  if (!file.open(argv[1], &error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 2;
  }
  const uint8_t* data = file.data();
  const size_t size = file.size();
  if (argc >= 3 && std::string(argv[2]) == "--dump") {
    PrintSink sink;
    new_ap::DecodeOptions options;
    options.use_gps_time = true;
    new_ap::decode({data, size}, new_ap::prescan({data, size}), options, sink);
    return 0;
  }
  if (argc >= 3 && std::string(argv[2]) == "--digest") {
    printDigest(data, size);
    return 0;
  }
  std::printf("%s: %.1f MB\n", argv[1], static_cast<double>(size) / 1e6);

  // Speed: the samples go nowhere, so what is measured is the walk and the decode.
  {
    old_ap::ParserOptions options;
    options.load_files = false;
    OldNullSink sink;
    const auto start = Clock::now();
    old_ap::Parser parser(data, size, std::move(options), &sink);
    report("old Parser (null sink)", secondsSince(start), size);
  }
  new_ap::PrescanResult info;
  {
    const auto start = Clock::now();
    info = new_ap::prescan({data, size});
    report("new prescan", secondsSince(start), size);
  }
  {
    NewNullSink sink;
    const auto start = Clock::now();
    const new_ap::DecodeResult result = new_ap::decode({data, size}, info, {}, sink);
    report("new decode (null sink)", secondsSince(start), size);
    std::printf("  %zu topics, %llu values\n", result.topics, static_cast<unsigned long long>(result.samples));
  }

  // What the info dialog does: no samples, only the parameters, files and messages (and the vehicle).
  {
    old_ap::ParserOptions options;
    options.load_files = true;
    const auto start = Clock::now();
    old_ap::Parser parser(data, size, std::move(options), nullptr);
    report("old Parser (dialog scan)", secondsSince(start), size);
  }
  {
    new_ap::ParameterCollector parameters;
    new_ap::FileCollector files;
    new_ap::MessageCollector messages;
    new_ap::VehicleCollector vehicle;
    const auto start = Clock::now();
    new_ap::walk({data, size}, {&parameters, &files, &messages, &vehicle});
    report("new walk (dialog scan)", secondsSince(start), size);
  }

  if (argc >= 3 && std::string(argv[2]) == "--speed") {
    return 0;  // only the timings above
  }

  // Correctness: the same topics, fields, rows and values, for each option the hosts use.
  int differences = 0;
  const auto compare_with_old = [&](const char* label, const pj_drone::io::MappedFile& log) {
    for (const bool gps_time : {false, true}) {
      for (const bool hash_instance : {false, true}) {
        const auto old_digests = compare_support::digestOld(log.data(), log.size(), hash_instance, gps_time);
        const auto new_digests = compare_support::digestNew(log.data(), log.size(), hash_instance, gps_time);
        const std::string diff = compare_support::describeDifferences(old_digests, new_digests);
        std::printf(
            "%s old vs new gps_time=%d hash_instance=%d: %zu topics, %s\n", label, gps_time, hash_instance,
            old_digests.size(), diff.empty() ? "identical" : "DIFFERENT");
        if (!diff.empty()) {
          std::printf("%s", diff.c_str());
          differences++;
        }
      }
    }
  };

  const auto compare_collected = [&](const char* label, const pj_drone::io::MappedFile& log) {
    for (const bool gps_time : {false, true}) {
      const auto start = Clock::now();
      const std::string diff = compare_support::describeCollectedDifferences(log.data(), log.size(), gps_time);
      std::printf(
          "%s collectors vs old gps_time=%d: %s (%.1f s)\n", label, gps_time, diff.empty() ? "identical" : "DIFFERENT",
          secondsSince(start));
      if (!diff.empty()) {
        std::printf("%s", diff.c_str());
        differences++;
      }
    }
  };

  if (argc < 3) {
    compare_with_old("original", file);
    compare_collected("original", file);
    return differences == 0 ? 0 : 1;
  }

  pj_drone::io::MappedFile reordered;
  if (!reordered.open(argv[2], &error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 2;
  }
  compare_with_old("reordered", reordered);
  compare_collected("original", file);  // what the collectors gather does not depend on the late metadata
  compare_collected("reordered", reordered);
  const std::string order_diff = compare_support::describeDifferences(
      compare_support::digestNew(data, size, false, true),
      compare_support::digestNew(reordered.data(), reordered.size(), false, true));
  std::printf("new on original vs new on reordered: %s\n", order_diff.empty() ? "identical" : "DIFFERENT");
  if (!order_diff.empty()) {
    std::printf("%s", order_diff.c_str());
    differences++;
  }
  return differences == 0 ? 0 : 1;
}
