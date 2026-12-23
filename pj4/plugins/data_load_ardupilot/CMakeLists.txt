# pugixml and nlohmann_json read the user's mode files in pj_drone::core (only when it finds them, so they are required
# here to keep that feature from being silently switched off); pugixml also reads LogMessages.xml in log_metadata.cpp.
find_package(pugixml REQUIRED)
find_package(nlohmann_json REQUIRED)

add_library(data_load_ardupilot SHARED ardupilot_source.cpp ardupilot_dialog.cpp ardupilot_markers.cpp ardupilot_log.cpp
  mode_overrides.cpp log_metadata.cpp host_topic_sink.cpp arrow_batch.cpp)
target_compile_options(data_load_ardupilot PRIVATE ${PJ_WARNING_FLAGS})
target_link_libraries(data_load_ardupilot PRIVATE
  plotjuggler_sdk::plugin_sdk
  pj_drone::core
  nlohmann_json::nlohmann_json
  pugixml::pugixml)
pj_configure_plugin(data_load_ardupilot
  FAMILIES        data_source dialog
  MANIFEST_FILE   ${CMAKE_CURRENT_SOURCE_DIR}/manifest.json
  MANIFEST_HEADER generated/ardupilot_manifest.hpp
  MANIFEST_VAR    kArdupilotManifest
)
pj_embed_file(data_load_ardupilot
  FILE     ${CMAKE_CURRENT_SOURCE_DIR}/ardupilot_info.ui
  HEADER   generated/ardupilot_info_ui.hpp
  VAR_NAME kArdupilotInfoUi
)

if(PJ_BUILD_TESTS)
  # The marker builder, the metadata reader, the host sink and the dialog are tested without a running host.
  add_executable(data_load_ardupilot_test tests/ardupilot_markers_test.cpp ardupilot_markers.cpp
    tests/ardupilot_log_test.cpp ardupilot_log.cpp tests/log_metadata_test.cpp log_metadata.cpp tests/host_topic_sink_test.cpp host_topic_sink.cpp
    tests/arrow_batch_test.cpp arrow_batch.cpp tests/ardupilot_dialog_test.cpp ardupilot_dialog.cpp mode_overrides.cpp)
  # The dialog includes the headers generated for the plugin; its test shares the BIN writer of the core tests.
  target_include_directories(data_load_ardupilot_test PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../core/tests)
  target_compile_options(data_load_ardupilot_test PRIVATE ${PJ_WARNING_FLAGS})
  target_link_libraries(data_load_ardupilot_test PRIVATE plotjuggler_sdk::plugin_sdk pj_drone::core
    nlohmann_json::nlohmann_json pugixml::pugixml GTest::gtest_main)
  add_test(NAME data_load_ardupilot_test COMMAND data_load_ardupilot_test)
endif()
