// SPDX-License-Identifier: MIT

#include "mode_overrides.hpp"

#include <fstream>
#include <sstream>

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot_new;

ap::ModeOverridesResult loadModeOverrides(const std::filesystem::path& path) {
  const auto fail = [](const char* why) {
    ap::ModeOverridesResult result;
    result.error = why;
    return result;
  };
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return fail("cannot open the file");
  }
  std::ostringstream text;
  text << file.rdbuf();
  if (file.bad()) {
    return fail("cannot read the file");
  }
  return ap::parseModeFile(text.str());
}

}  // namespace ardupilot_detail
