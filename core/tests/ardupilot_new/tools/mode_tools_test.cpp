#include "pj_drone_core/ardupilot_new/tools/mode_tools.hpp"

#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

using namespace pj_drone::ardupilot_new;

namespace {

// Whether this build can read a MAVLink XML / JSON mode file (pugixml / nlohmann_json found at configure time).
#ifdef PJ_DRONE_HAS_MODE_XML
constexpr bool kHasModeXml = true;
#else
constexpr bool kHasModeXml = false;
#endif

#ifdef PJ_DRONE_HAS_MODE_JSON
constexpr bool kHasModeJson = true;
#else
constexpr bool kHasModeJson = false;
#endif

#define SKIP_WITHOUT_XML()                                   \
  if (!kHasModeXml) {                                        \
    GTEST_SKIP() << "built without pugixml: no XML support"; \
  }

#define SKIP_WITHOUT_JSON()                                         \
  if (!kHasModeJson) {                                              \
    GTEST_SKIP() << "built without nlohmann_json: no JSON support"; \
  }

std::string wrap(const std::string& enum_xml) {
  return "<mavlink><enums>" + enum_xml + "</enums></mavlink>";
}

VehicleInfo vehicle(VehicleType type, std::string firmware = "") {
  VehicleInfo info;
  info.type = type;
  info.firmware = std::move(firmware);
  return info;
}

}  // namespace

// ---- XML ----

TEST(ModeToolsXml, WithoutSupportItFailsInsteadOfPretending) {
  if (kHasModeXml) {
    GTEST_SKIP() << "built with pugixml";
  }
  const ModeOverridesResult result = parseModeFile(wrap(""));
  EXPECT_TRUE(result.overrides.empty());
  EXPECT_FALSE(result.error.empty());
}

TEST(ModeToolsXml, NameIsTheCollapsedDescriptionElseTheEnumNameWithoutItsPrefix) {
  SKIP_WITHOUT_XML();
  const ModeOverridesResult result = parseModeFile(wrap(R"(
    <enum name="COPTER_MODE">
      <entry value="2" name="COPTER_MODE_ALT_HOLD"><description>  ALT
         HOLD </description></entry>
      <entry value="5" name="COPTER_MODE_LOITER"/>
    </enum>
    <enum name="SOMETHING_ELSE"><entry value="1" name="SOMETHING_ELSE_X"/></enum>)"));
  ASSERT_TRUE(result.error.empty()) << result.error;
  ASSERT_EQ(result.overrides.size(), 1u);
  EXPECT_EQ(result.overrides[0].vehicle, VehicleType::kCopter);
  EXPECT_TRUE(result.overrides[0].match.empty());
  EXPECT_EQ(result.overrides[0].modes.at(2), "ALT HOLD");
  EXPECT_EQ(result.overrides[0].modes.at(5), "LOITER");
}

TEST(ModeToolsXml, RejectsTheWholeFileOnTheFirstProblem) {
  SKIP_WITHOUT_XML();
  const auto rejected = [](const std::string& xml) { return !parseModeFile(xml).error.empty(); };
  EXPECT_TRUE(rejected("<mavlink><enums>"));                          // not XML
  EXPECT_TRUE(rejected(wrap("")));                                    // none of the five enums
  EXPECT_TRUE(rejected(wrap(R"(<enum name="PLANE_MODE"></enum>)")));  // no entries
  EXPECT_TRUE(rejected(wrap(R"(<enum name="PLANE_MODE">
      <entry value="256" name="PLANE_MODE_X"/></enum>)")));           // out of range
  EXPECT_TRUE(rejected(wrap(R"(<enum name="PLANE_MODE">
      <entry value="1" name="PLANE_MODE_X"/><entry value="1" name="PLANE_MODE_Y"/></enum>)")));  // duplicate
  EXPECT_TRUE(rejected(wrap(R"(<enum name="PLANE_MODE">
      <entry value="1" name="OTHER_X"/></enum>)")));                                             // no name to show
}

// Drift check: the built-in tables are generated from this file by core/scripts/gen_mode_tables.py, the run-time
// reader is parseModeFile. They are two implementations of one rule and must agree on the real dialect.
TEST(ModeToolsXml, ReadsTheDialectFileLikeTheBuiltInTables) {
  SKIP_WITHOUT_XML();
  std::ifstream file(PJ_ARDUPILOTMEGA_XML, std::ios::binary);
  ASSERT_TRUE(file) << PJ_ARDUPILOTMEGA_XML;
  std::ostringstream text;
  text << file.rdbuf();

  const ModeOverridesResult parsed = parseModeFile(text.str());
  ASSERT_TRUE(parsed.error.empty()) << parsed.error;

  ASSERT_EQ(parsed.overrides.size(), 5u);               // Copter, Plane, Rover, Sub, Tracker
  for (const ModeOverride& entry : parsed.overrides) {  // in the file's order, which is not the built-in one
    ASSERT_TRUE(entry.vehicle.has_value());
    const ModeOverride* expected = resolveModeOverride({}, vehicle(*entry.vehicle));
    ASSERT_NE(expected, nullptr) << vehicleName(*entry.vehicle);
    EXPECT_EQ(entry.match, expected->match) << vehicleName(*entry.vehicle);
    EXPECT_EQ(entry.modes, expected->modes) << vehicleName(*entry.vehicle);
  }
}

// ---- JSON ----

TEST(ModeToolsJson, WithoutSupportItFailsInsteadOfPretending) {
  if (kHasModeJson) {
    GTEST_SKIP() << "built with nlohmann_json";
  }
  const ModeOverridesResult result = parseModeFile(R"({"firmwares": []})");
  EXPECT_TRUE(result.overrides.empty());
  EXPECT_FALSE(result.error.empty());
}

TEST(ModeToolsJson, ReadsMatchAndModes) {
  SKIP_WITHOUT_JSON();
  const ModeOverridesResult result = parseModeFile(R"({"firmwares": [
    {"match": "MyBuild", "modes": {"0": "STABILIZE", "30": "FOO"}},
    {"modes": {"5": "LOITER"}}]})");
  ASSERT_TRUE(result.error.empty()) << result.error;
  ASSERT_EQ(result.overrides.size(), 2u);
  EXPECT_FALSE(result.overrides[0].vehicle.has_value());
  EXPECT_EQ(result.overrides[0].match, "MyBuild");
  EXPECT_EQ(result.overrides[0].modes.at(30), "FOO");
  EXPECT_TRUE(result.overrides[1].match.empty());
  EXPECT_EQ(result.overrides[1].modes.at(5), "LOITER");
}

TEST(ModeToolsJson, RejectsTheWholeFileOnTheFirstProblem) {
  SKIP_WITHOUT_JSON();
  const auto rejected = [](const std::string& json) { return !parseModeFile(json).error.empty(); };
  EXPECT_TRUE(rejected("{"));                                                        // not JSON
  EXPECT_TRUE(rejected("[]"));                                                       // not an object
  EXPECT_TRUE(rejected(R"({"firmwares": 1})"));                                      // not an array
  EXPECT_TRUE(rejected(R"({"firmwares": [1]})"));                                    // entry not an object
  EXPECT_TRUE(rejected(R"({"firmwares": [{"match": 1, "modes": {"0": "A"}}]})"));    // match not a string
  EXPECT_TRUE(rejected(R"({"firmwares": [{"modes": {}}]})"));                        // empty enum
  EXPECT_TRUE(rejected(R"({"firmwares": [{"modes": {"256": "A"}}]})"));              // out of range
  EXPECT_TRUE(rejected(R"({"firmwares": [{"modes": {"x": "A"}}]})"));                // not a number
  EXPECT_TRUE(rejected(R"({"firmwares": [{"modes": {"0": ""}}]})"));                 // no name to show
  EXPECT_TRUE(rejected(R"({"firmwares": [{"modes": {"0": "A"}}, {"modes": 1}]})"));  // a later entry spoils all
}

TEST(ModeToolsFile, FormatIsPickedFromTheContent) {
  SKIP_WITHOUT_JSON();
  // A BOM and blanks before '<' still mean XML; without XML support that is the error, not a JSON complaint.
  const ModeOverridesResult xml = parseModeFile("\xEF\xBB\xBF \n<mavlink/>");
  EXPECT_FALSE(xml.error.empty());
  EXPECT_EQ(xml.error.find("JSON"), std::string::npos) << xml.error;
  EXPECT_TRUE(parseModeFile(R"({"firmwares": []})").error.empty());
}
