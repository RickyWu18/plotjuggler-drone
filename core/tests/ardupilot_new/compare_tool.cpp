// SPDX-License-Identifier: MIT

// pj_drone_ardupilot_compare <log.BIN> [reordered.BIN | --speed]: times the old Parser and the new prescan + decode on
// one log, then checks that they deliver the same thing. Exit code 1 when they differ.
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
  new_ap::LogInfo info;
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
    new_ap::ExtractOptions options;
    options.want = new_ap::Want::kParameters | new_ap::Want::kFiles | new_ap::Want::kMessages;
    const auto start = Clock::now();
    const new_ap::ExtractResult result = new_ap::extract({data, size}, options);
    report("new extract (dialog scan)", secondsSince(start), size);
    (void)result;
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

  const auto compare_extract = [&](const char* label, const pj_drone::io::MappedFile& log) {
    for (const bool gps_time : {false, true}) {
      const auto start = Clock::now();
      const std::string diff = compare_support::describeExtractDifferences(log.data(), log.size(), gps_time);
      std::printf(
          "%s extract vs old gps_time=%d: %s (%.1f s)\n", label, gps_time, diff.empty() ? "identical" : "DIFFERENT",
          secondsSince(start));
      if (!diff.empty()) {
        std::printf("%s", diff.c_str());
        differences++;
      }
    }
  };

  if (argc < 3) {
    compare_with_old("original", file);
    compare_extract("original", file);
    return differences == 0 ? 0 : 1;
  }

  pj_drone::io::MappedFile reordered;
  if (!reordered.open(argv[2], &error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 2;
  }
  compare_with_old("reordered", reordered);
  compare_extract("original", file);  // what extract() gathers does not depend on the late metadata
  compare_extract("reordered", reordered);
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
