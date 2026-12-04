# Geometry and trajectory building are plain C++ (no SDK), so tests exercise them without a host.
add_library(trajectory_creator_core STATIC trajectory_math.cpp trajectory_builder.cpp)
set_target_properties(trajectory_creator_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(trajectory_creator_core PUBLIC cxx_std_20)
target_compile_options(trajectory_creator_core PRIVATE ${PJ_WARNING_FLAGS})
target_include_directories(trajectory_creator_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_library(toolbox_trajectory_creator SHARED trajectory_creator.cpp)
target_compile_options(toolbox_trajectory_creator PRIVATE ${PJ_WARNING_FLAGS})
target_link_libraries(toolbox_trajectory_creator PRIVATE
  plotjuggler_sdk::plugin_sdk
  trajectory_creator_core
  nlohmann_json::nlohmann_json)
pj_configure_plugin(toolbox_trajectory_creator
  FAMILIES        toolbox dialog
  MANIFEST_FILE   ${CMAKE_CURRENT_SOURCE_DIR}/manifest.json
  MANIFEST_HEADER generated/trajectory_creator_manifest.hpp
  MANIFEST_VAR    kTrajectoryCreatorManifest
)
pj_embed_file(toolbox_trajectory_creator
  FILE     ${CMAKE_CURRENT_SOURCE_DIR}/trajectory_creator.ui
  HEADER   generated/trajectory_creator_ui.hpp
  VAR_NAME kTrajectoryCreatorUi
)

if(PJ_BUILD_TESTS)
  add_executable(toolbox_trajectory_creator_test tests/trajectory_test.cpp)
  target_compile_options(toolbox_trajectory_creator_test PRIVATE ${PJ_WARNING_FLAGS})
  target_link_libraries(toolbox_trajectory_creator_test PRIVATE trajectory_creator_core GTest::gtest_main)
  add_test(NAME toolbox_trajectory_creator_test COMMAND toolbox_trajectory_creator_test)

  add_executable(toolbox_trajectory_creator_plugin_test tests/plugin_test.cpp)
  target_compile_options(toolbox_trajectory_creator_plugin_test PRIVATE ${PJ_WARNING_FLAGS})
  target_compile_definitions(toolbox_trajectory_creator_plugin_test PRIVATE
    PJ_TRAJECTORY_PLUGIN_PATH="$<TARGET_FILE:toolbox_trajectory_creator>")
  add_dependencies(toolbox_trajectory_creator_plugin_test toolbox_trajectory_creator)
  target_link_libraries(toolbox_trajectory_creator_plugin_test PRIVATE
    plotjuggler_sdk::plugin_host
    plotjuggler_sdk::plugin_sdk
    nlohmann_json::nlohmann_json
    GTest::gtest_main)
  add_test(NAME toolbox_trajectory_creator_plugin_test COMMAND toolbox_trajectory_creator_plugin_test)
endif()
