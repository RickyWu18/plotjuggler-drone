// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/tools/mode_tools.hpp"

#include <charconv>
#include <string>
#include <system_error>
#include <utility>

#ifdef PJ_DRONE_HAS_MODE_XML
#include <pugixml.hpp>
#endif
#ifdef PJ_DRONE_HAS_MODE_JSON
#include <nlohmann/json.hpp>
#endif

namespace pj_drone::ardupilot_new {

namespace {

ModeOverridesResult failure(std::string why) {
  ModeOverridesResult result;
  result.error = std::move(why);
  return result;
}

// A decimal mode number from 0 to 255 and nothing else.
[[maybe_unused]] bool parseModeNumber(std::string_view text, int* out) {
  const char* end = text.data() + text.size();
  const auto parsed = std::from_chars(text.data(), end, *out);
  return parsed.ec == std::errc() && parsed.ptr == end && *out >= 0 && *out <= 255;
}

// XML if the first character after an optional UTF-8 BOM and whitespace is '<'.
bool looksLikeXml(std::string_view text) {
  const size_t start = text.substr(0, 3) == "\xEF\xBB\xBF" ? 3 : 0;
  const size_t first = text.find_first_not_of(" \t\r\n", start);
  return first != std::string_view::npos && text[first] == '<';
}

#ifdef PJ_DRONE_HAS_MODE_XML

ModeOverridesResult dialectFailure(const std::string& why) {
  return failure("not usable ardupilotmega.xml: " + why);
}

struct DialectModeEnum {
  std::string_view name;
  VehicleType vehicle;
};
constexpr DialectModeEnum kDialectModeEnums[] = {
    {"COPTER_MODE", VehicleType::kCopter}, {"PLANE_MODE", VehicleType::kPlane},     {"ROVER_MODE", VehicleType::kRover},
    {"SUB_MODE", VehicleType::kSub},       {"TRACKER_MODE", VehicleType::kTracker},
};

// The whitespace-collapsed text: runs of blanks become one space, none at either end.
std::string collapseSpaces(std::string_view text) {
  std::string out;
  bool pending_space = false;
  for (const char c : text) {
    if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
      pending_space = !out.empty();
    } else {
      if (pending_space) {
        out += ' ';
        pending_space = false;
      }
      out += c;
    }
  }
  return out;
}

ModeOverridesResult parseMavlinkDialect(std::string_view xml) {
  pugi::xml_document doc;
  const pugi::xml_parse_result parsed = doc.load_buffer(xml.data(), xml.size());
  if (!parsed) {
    return dialectFailure(std::string(parsed.description()) + " (byte " + std::to_string(parsed.offset) + ")");
  }

  ModeOverridesResult result;
  for (const pugi::xml_node enum_node : doc.child("mavlink").child("enums").children("enum")) {
    const std::string_view enum_name = enum_node.attribute("name").value();
    const DialectModeEnum* known = nullptr;
    for (const DialectModeEnum& candidate : kDialectModeEnums) {
      if (candidate.name == enum_name) {
        known = &candidate;
        break;
      }
    }
    if (known == nullptr) {
      continue;
    }

    ModeOverride entry;
    entry.vehicle = known->vehicle;
    const std::string prefix = std::string(known->name) + "_";
    for (const pugi::xml_node item : enum_node.children("entry")) {
      int number = 0;
      if (!parseModeNumber(item.attribute("value").value(), &number)) {
        return dialectFailure(std::string(known->name) + ": entry value must be an integer from 0 to 255");
      }
      std::string text = collapseSpaces(item.child("description").text().get());
      if (text.empty()) {  // the enum name without its prefix backs the description up
        const std::string_view name = item.attribute("name").value();
        if (name.substr(0, prefix.size()) == prefix) {
          text = std::string(name.substr(prefix.size()));
        }
      }
      if (text.empty()) {
        return dialectFailure(std::string(known->name) + ": entry " + std::to_string(number) + " has no name");
      }
      if (!entry.modes.emplace(number, std::move(text)).second) {
        return dialectFailure(std::string(known->name) + ": duplicate value " + std::to_string(number));
      }
    }
    if (entry.modes.empty()) {
      return dialectFailure(std::string(known->name) + " has no entries");
    }
    result.overrides.push_back(std::move(entry));
  }

  if (result.overrides.empty()) {
    return dialectFailure("none of COPTER_MODE, PLANE_MODE, ROVER_MODE, SUB_MODE, TRACKER_MODE was found");
  }
  return result;
}

#else

ModeOverridesResult parseMavlinkDialect(std::string_view /*xml*/) {
  return failure("this build cannot read MAVLink XML");
}

#endif  // PJ_DRONE_HAS_MODE_XML

#ifdef PJ_DRONE_HAS_MODE_JSON

ModeOverridesResult parseJson(std::string_view text) {
  const nlohmann::json root = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
  if (root.is_discarded()) {
    return failure("not valid JSON");
  }
  if (!root.is_object()) {
    return failure("the top level must be an object");
  }
  const auto firmwares = root.find("firmwares");
  if (firmwares == root.end() || !firmwares->is_array()) {
    return failure("\"firmwares\" must be an array");
  }

  ModeOverridesResult result;
  size_t index = 0;
  for (const auto& item : *firmwares) {
    const std::string where = "firmwares[" + std::to_string(index++) + "]: ";
    if (!item.is_object()) {
      return failure(where + "must be an object");
    }
    ModeOverride entry;

    if (const auto it = item.find("match"); it != item.end()) {
      if (!it->is_string()) {
        return failure(where + "\"match\" must be a string");
      }
      entry.match = it->get<std::string>();
    }

    const auto modes = item.find("modes");
    if (modes == item.end() || !modes->is_object() || modes->empty()) {
      return failure(where + "\"modes\" must be a non-empty object");
    }
    for (const auto& [key, value] : modes->items()) {
      int mode = 0;
      if (!parseModeNumber(key, &mode)) {
        return failure(where + "mode number \"" + key + "\" must be an integer from 0 to 255");
      }
      if (!value.is_string() || value.get<std::string>().empty()) {
        return failure(where + "the name of mode " + key + " must be a non-empty string");
      }
      entry.modes[mode] = value.get<std::string>();
    }
    result.overrides.push_back(std::move(entry));
  }
  return result;
}

#else

ModeOverridesResult parseJson(std::string_view /*text*/) {
  return failure("this build cannot read a JSON mode file");
}

#endif  // PJ_DRONE_HAS_MODE_JSON

}  // namespace

ModeOverridesResult parseModeFile(std::string_view content) {
  return looksLikeXml(content) ? parseMavlinkDialect(content) : parseJson(content);
}

}  // namespace pj_drone::ardupilot_new
