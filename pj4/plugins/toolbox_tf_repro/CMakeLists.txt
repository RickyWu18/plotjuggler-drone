add_library(toolbox_tf_repro SHARED tf_repro_plugin.cpp)
target_compile_options(toolbox_tf_repro PRIVATE ${PJ_WARNING_FLAGS})
target_link_libraries(toolbox_tf_repro PRIVATE plotjuggler_sdk::plugin_sdk)
pj_configure_plugin(toolbox_tf_repro
  FAMILIES        toolbox dialog
  MANIFEST_FILE   ${CMAKE_CURRENT_SOURCE_DIR}/manifest.json
  MANIFEST_HEADER generated/tf_repro_manifest.hpp
  MANIFEST_VAR    kTfReproManifest
)
pj_embed_file(toolbox_tf_repro
  FILE     ${CMAKE_CURRENT_SOURCE_DIR}/tf_repro.ui
  HEADER   generated/tf_repro_ui.hpp
  VAR_NAME kTfReproUi
)
