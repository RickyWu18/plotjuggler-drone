find_package(asio REQUIRED)

add_library(data_stream_mavlink SHARED mavlink_source.cpp)
target_compile_options(data_stream_mavlink PRIVATE ${PJ_WARNING_FLAGS})
target_link_libraries(data_stream_mavlink PRIVATE
  plotjuggler_sdk::plugin_sdk
  pj_drone::core
  nlohmann_json::nlohmann_json
  asio::asio)
pj_configure_plugin(data_stream_mavlink
  FAMILIES        data_source dialog
  MANIFEST_FILE   ${CMAKE_CURRENT_SOURCE_DIR}/manifest.json
  MANIFEST_HEADER generated/mavlink_manifest.hpp
  MANIFEST_VAR    kMavlinkManifest
)
pj_embed_file(data_stream_mavlink
  FILE     ${CMAKE_CURRENT_SOURCE_DIR}/mavlink_connect.ui
  HEADER   generated/mavlink_connect_ui.hpp
  VAR_NAME kMavlinkConnectUi
)

if(PJ_BUILD_TESTS)
  # The transports and the dialog are header-only, tested without a running host.
  add_executable(data_stream_mavlink_test tests/transport_test.cpp tests/mavlink_dialog_test.cpp)
  target_compile_options(data_stream_mavlink_test PRIVATE ${PJ_WARNING_FLAGS})
  # The dialog includes the manifest and .ui headers that the plugin target generates.
  add_dependencies(data_stream_mavlink_test data_stream_mavlink)
  target_include_directories(data_stream_mavlink_test PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated)
  target_link_libraries(data_stream_mavlink_test PRIVATE plotjuggler_sdk::plugin_sdk pj_drone::core
    nlohmann_json::nlohmann_json asio::asio GTest::gtest_main)
  add_test(NAME data_stream_mavlink_test COMMAND data_stream_mavlink_test)
endif()
