// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/log_metadata.hpp"

#include <cstddef>
#include <utility>

#include "pj_drone_core/ardupilot/deferred_descriptions.hpp"

namespace pj_drone::ardupilot {

namespace {

// The shapes of the tables in pj_drone_log_messages.inc (see scripts/gen_log_messages.py).
struct FieldDoc {
  const char* name;
  const char* description;
  const char* unit;
};
struct MessageDoc {
  const char* name;
  const char* description;
  const FieldDoc* fields;
  size_t field_count;
};
struct VehicleDoc {
  const char* git_sha;
  const MessageDoc* messages;
  size_t message_count;
};

#include "pj_drone_log_messages.inc"

LogMetadata fromDoc(const VehicleDoc& doc) {
  LogMetadata metadata;
  metadata.git_sha = doc.git_sha;
  for (size_t i = 0; i < doc.message_count; ++i) {
    const MessageDoc& message = doc.messages[i];
    MessageMetadata& out = metadata.messages[message.name];
    out.description = message.description;
    for (size_t j = 0; j < message.field_count; ++j) {
      out.fields[message.fields[j].name] = {message.fields[j].description, message.fields[j].unit};
    }
  }
  return metadata;
}

}  // namespace

const LogMetadata* builtinLogMetadata(VehicleType vehicle) {
  switch (vehicle) {
    case VehicleType::kCopter:
    case VehicleType::kHeli: {
      static const LogMetadata copter = fromDoc(kCopterDoc);
      return &copter;
    }
    case VehicleType::kPlane: {
      static const LogMetadata plane = fromDoc(kPlaneDoc);
      return &plane;
    }
    case VehicleType::kRover: {
      static const LogMetadata rover = fromDoc(kRoverDoc);
      return &rover;
    }
    case VehicleType::kSub: {
      static const LogMetadata sub = fromDoc(kSubDoc);
      return &sub;
    }
    case VehicleType::kUnknown:
    case VehicleType::kTracker:
    case VehicleType::kPeriph:
    case VehicleType::kBlimp:
      return nullptr;
  }
  return nullptr;
}

const LogMetadata* chooseLogMetadata(const LogMetadata* user, VehicleType vehicle) {
  return user != nullptr ? user : builtinLogMetadata(vehicle);
}

void DeferredDescriptions::add(size_t group, std::string message, std::vector<FieldSpec> fields) {
  groups_.push_back({group, std::move(message), std::move(fields)});
}

void DeferredDescriptions::flush(SampleSink& sink, const LogMetadata& metadata) {
  GroupDescription description;
  for (const Group& group : groups_) {
    const auto message = metadata.messages.find(group.message);
    if (message == metadata.messages.end()) {
      continue;
    }
    description.description = message->second.description;
    description.fields.clear();
    for (const FieldSpec& spec : group.fields) {
      const auto known = message->second.fields.find(spec.name);
      FieldMetadata field = known == message->second.fields.end() ? FieldMetadata{} : known->second;
      if (!spec.unit.empty()) {
        field.unit = spec.unit;
      }
      description.fields.push_back(std::move(field));
    }
    sink.describeGroup(group.group, description);
  }
  groups_.clear();
}

}  // namespace pj_drone::ardupilot
