set(viosim_app_source_dir "${CMAKE_CURRENT_LIST_DIR}")

add_executable(viosim "${viosim_app_source_dir}/main.cpp")
target_link_libraries(viosim PRIVATE viosim_core)

if(BUILD_TESTING)
  # Explicit hardware test; do not require an EGL GPU in the regular CTest suite.
  add_executable(test_viosim_gpu_rays "${viosim_app_source_dir}/test_gpu_rays.cpp")
  target_link_libraries(test_viosim_gpu_rays PRIVATE viosim_core)
endif()

add_executable(viosim_lab_preview "${viosim_app_source_dir}/lab_preview.cpp")
target_link_libraries(viosim_lab_preview PRIVATE viosim_core)

# Track asset-only edits even when no C++ source needs rebuilding.
set(asset_root "${viosim_app_source_dir}/../assets")
file(GLOB_RECURSE assets CONFIGURE_DEPENDS RELATIVE "${asset_root}" "${asset_root}/*")
foreach(asset IN LISTS assets)
  configure_file("${asset_root}/${asset}" "${CMAKE_CURRENT_BINARY_DIR}/assets/${asset}" COPYONLY)
endforeach()
if(CMAKE_CONFIGURATION_TYPES OR CMAKE_RUNTIME_OUTPUT_DIRECTORY)
  list(TRANSFORM assets PREPEND "${asset_root}/")
  set_property(TARGET viosim APPEND PROPERTY LINK_DEPENDS "${assets}")
  add_custom_command(TARGET viosim POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${asset_root}" "$<TARGET_FILE_DIR:viosim>/assets")
endif()

install(TARGETS viosim RUNTIME DESTINATION bin)
install(TARGETS viosim_lab_preview RUNTIME DESTINATION bin)
