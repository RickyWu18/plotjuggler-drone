// SPDX-License-Identifier: MIT

#include "log_metadata.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <pugixml.hpp>
#include <sstream>

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot_new;

namespace {

LogMetadataResult fail(std::string message) {
  LogMetadataResult result;
  result.error = std::move(message);
  return result;
}

/// Runs of space, tab, CR and LF become one space and the ends are trimmed. scripts/gen_log_messages.py (str.split)
/// also treats \v, \f and Unicode spaces such as NBSP as whitespace; upstream descriptions do not use them.
std::string collapse(std::string_view text) {
  std::string out;
  bool pending_space = false;
  for (char ch : text) {
    if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
      pending_space = !out.empty();
    } else {
      if (pending_space) {
        out += ' ';
        pending_space = false;
      }
      out += ch;
    }
  }
  return out;
}

// XML if the first character after an optional UTF-8 BOM and whitespace is '<'.
bool looksLikeXml(std::string_view text) {
  const size_t start = text.substr(0, 3) == "\xEF\xBB\xBF" ? 3 : 0;
  const size_t first = text.find_first_not_of(" \t\r\n", start);
  return first != std::string_view::npos && text[first] == '<';
}

LogMetadataResult parseJson(std::string_view text) {
  const nlohmann::json root = nlohmann::json::parse(text, nullptr, false);
  if (root.is_discarded()) {
    return fail("not valid JSON");
  }
  if (!root.is_object()) {
    return fail("the top level must be an object");
  }
  const auto formats = root.find("logformats");
  if (formats == root.end() || !formats->is_array()) {
    return fail("\"logformats\" must be an array");
  }

  LogMetadataResult result;
  if (const auto firmware = root.find("firmware"); firmware != root.end() && firmware->is_object()) {
    if (const auto sha = firmware->find("git_sha"); sha != firmware->end() && sha->is_string()) {
      result.metadata.git_sha = sha->get<std::string>();
    }
  }

  const auto text_of = [](const nlohmann::json& item, const char* key) {
    const auto it = item.find(key);
    return it != item.end() && it->is_string() ? collapse(it->get<std::string>()) : std::string{};
  };
  const auto description_of = [&](const nlohmann::json& item) { return text_of(item, "description"); };
  const auto name_of = [](const nlohmann::json& item) {
    const auto it = item.find("name");
    return item.is_object() && it != item.end() && it->is_string() ? it->get<std::string>() : std::string{};
  };

  size_t index = 0;
  for (const auto& format : *formats) {
    const std::string where = "logformats[" + std::to_string(index++) + "]: ";
    const std::string name = name_of(format);
    if (name.empty()) {
      return fail(where + "\"name\" must be a non-empty string");
    }
    ap::MessageMetadata message;
    message.description = description_of(format);
    if (const auto fields = format.find("fields"); fields != format.end()) {
      if (!fields->is_array()) {
        return fail(where + "\"fields\" must be an array");
      }
      for (const auto& field : *fields) {
        const std::string field_name = name_of(field);
        if (field_name.empty()) {
          return fail(where + "a field has no \"name\"");
        }
        message.fields[field_name] = {description_of(field), text_of(field, "units")};
      }
    }
    result.metadata.messages[name] = std::move(message);
  }
  if (result.metadata.messages.empty()) {
    return fail("\"logformats\" has no messages");
  }
  return result;
}

LogMetadataResult parseXml(std::string_view text) {
  pugi::xml_document doc;
  if (!doc.load_buffer(text.data(), text.size())) {
    return fail("not valid XML");
  }
  const pugi::xml_node root = doc.child("loggermessagefile");
  if (!root) {
    return fail("the root element must be <loggermessagefile>");
  }

  LogMetadataResult result;
  result.metadata.git_sha = root.child("firmware").attribute("git_sha").as_string();
  size_t index = 0;
  for (const pugi::xml_node format : root.children("logformat")) {
    const std::string where = "logformat #" + std::to_string(index++) + ": ";
    const std::string name = format.attribute("name").as_string();
    if (name.empty()) {
      return fail(where + "\"name\" is missing");
    }
    ap::MessageMetadata message;
    message.description = collapse(format.child_value("description"));
    for (const pugi::xml_node field : format.child("fields").children("field")) {
      const std::string field_name = field.attribute("name").as_string();
      if (field_name.empty()) {
        return fail(where + "a <field> has no \"name\"");
      }
      message.fields[field_name] = {
          collapse(field.child_value("description")), collapse(field.attribute("units").as_string())};
    }
    result.metadata.messages[name] = std::move(message);
  }
  if (result.metadata.messages.empty()) {
    return fail("no <logformat> found");
  }
  return result;
}

}  // namespace

LogMetadataResult parseLogMetadata(std::string_view text) {
  return looksLikeXml(text) ? parseXml(text) : parseJson(text);
}

LogMetadataResult loadLogMetadata(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return fail("cannot open the file");
  }
  std::ostringstream text;
  text << file.rdbuf();
  if (file.bad()) {
    return fail("cannot read the file");
  }
  return parseLogMetadata(text.str());
}

}  // namespace ardupilot_detail
