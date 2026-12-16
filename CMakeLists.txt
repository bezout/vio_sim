cmake_minimum_required(VERSION 3.16)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(VioSim VERSION 1.0.0 LANGUAGES CXX)
  include(CTest)
  set(VIOSIM_STANDALONE ON)
else()
  set(VIOSIM_STANDALONE OFF)
endif()

option(VIOSIM_BUILD_APPS "Build the dataset generator and preview applications" ${VIOSIM_STANDALONE})

set(VIOSIM_CORE_SOURCES
  src/benchmark.cpp
  src/camera.cpp
  src/config.cpp
  src/dataset.cpp
  src/dataset_metadata.cpp
  src/target_export.cpp
  src/xvisio_office.cpp
  src/gpu/context.cpp
  src/gpu/resources.cpp
  src/gpu/renderer.cpp
  src/image.cpp
  src/lab_room.cpp
  src/mesh_scene.cpp
  src/renderer.cpp
  src/scene.cpp
  src/simulation.cpp
  src/trajectory.cpp
  src/truth.cpp)

option(VIOSIM_OPENMP "Enable parallel VioSim frame rendering" ON)
option(VIOSIM_GPU "Enable the optional EGL/OpenGL compute renderer" ON)
option(VIOSIM_TEST_GPU "Register hardware GPU tests with CTest" OFF)

add_subdirectory(long_motion)
if(LIBMODE STREQUAL "SHARED")
  set_property(TARGET viosim_long_motion PROPERTY POSITION_INDEPENDENT_CODE ON)
endif()

find_package(PNG REQUIRED)
if(VIOSIM_OPENMP)
  find_package(OpenMP QUIET COMPONENTS CXX)
endif()

add_library(viosim_core ${LIBMODE} ${VIOSIM_CORE_SOURCES})
target_compile_features(viosim_core PUBLIC cxx_std_17)
target_include_directories(viosim_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
execute_process(COMMAND git describe --always --dirty --abbrev=12
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  OUTPUT_VARIABLE VIOSIM_REVISION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT VIOSIM_REVISION)
  set(VIOSIM_REVISION unknown)
endif()
target_compile_definitions(viosim_core PRIVATE
  VIOSIM_REVISION="${VIOSIM_REVISION}"
  VIOSIM_SOURCE_ASSETS="${CMAKE_CURRENT_SOURCE_DIR}/assets/textures")
target_link_libraries(viosim_core PUBLIC PNG::PNG PRIVATE viosim::long_motion)

if(VIOSIM_GPU AND UNIX AND NOT APPLE)
  find_path(VIOSIM_EGL_INCLUDE_DIR EGL/egl.h)
  find_path(VIOSIM_OPENGL_INCLUDE_DIR GL/glcorearb.h)
  find_library(VIOSIM_EGL_LIBRARY EGL)
  find_library(VIOSIM_OPENGL_LIBRARY GL)
  if(VIOSIM_EGL_INCLUDE_DIR AND VIOSIM_OPENGL_INCLUDE_DIR AND
     VIOSIM_EGL_LIBRARY AND VIOSIM_OPENGL_LIBRARY)
    target_compile_definitions(viosim_core PRIVATE VIOSIM_HAVE_EGL_OPENGL)
    target_include_directories(viosim_core PRIVATE
      ${VIOSIM_EGL_INCLUDE_DIR} ${VIOSIM_OPENGL_INCLUDE_DIR})
    target_link_libraries(viosim_core PRIVATE
      ${VIOSIM_EGL_LIBRARY} ${VIOSIM_OPENGL_LIBRARY})
    set(VIOSIM_HAVE_GPU ON)
    message(STATUS "VioSim EGL/OpenGL compute renderer enabled")
  else()
    message(WARNING "VioSim GPU renderer disabled: EGL/OpenGL development files not found")
  endif()
endif()

if(VIOSIM_OPENMP AND OpenMP_CXX_FOUND)
  target_link_libraries(viosim_core PUBLIC OpenMP::OpenMP_CXX)
endif()

install(TARGETS viosim_core DESTINATION lib)
install(DIRECTORY include/viosim DESTINATION include)
install(DIRECTORY assets DESTINATION share/viosim)
install(DIRECTORY examples DESTINATION share/viosim)

if(BUILD_TESTING)
  add_executable(test_viosim_office test_office.cpp)
  target_link_libraries(test_viosim_office PRIVATE viosim_core)
  add_test(NAME viosim_office COMMAND $<TARGET_FILE:test_viosim_office>
      ${CMAKE_CURRENT_SOURCE_DIR}/examples/xvisio-fr-loop-walk.yaml ${CMAKE_CURRENT_SOURCE_DIR}/assets/textures)
  set_tests_properties(viosim_office PROPERTIES LABELS "integration;viosim;geometry")
  add_executable(test_viosim_surface_ids test_surface_ids.cpp)
  target_link_libraries(test_viosim_surface_ids PRIVATE viosim_core)
  add_test(NAME viosim_surface_ids COMMAND $<TARGET_FILE:test_viosim_surface_ids> ${CMAKE_CURRENT_BINARY_DIR})
  add_executable(test_viosim_rounded_shapes test_rounded_shapes.cpp)
  target_link_libraries(test_viosim_rounded_shapes PRIVATE viosim_core)
  add_test(NAME viosim_rounded_shapes COMMAND $<TARGET_FILE:test_viosim_rounded_shapes>)
  set_tests_properties(viosim_surface_ids viosim_rounded_shapes PROPERTIES LABELS "unit;viosim;geometry")
  add_executable(test_viosim_kbcm test_kbcm.cpp)
  target_link_libraries(test_viosim_kbcm PRIVATE viosim_core)
  add_test(NAME viosim_kbcm COMMAND $<TARGET_FILE:test_viosim_kbcm>)
  set_tests_properties(viosim_kbcm PROPERTIES LABELS "unit;viosim;geometry")
  add_executable(test_viosim_three_tags test_three_tags.cpp)
  target_link_libraries(test_viosim_three_tags PRIVATE viosim_core)
  add_test(NAME viosim_three_tags COMMAND $<TARGET_FILE:test_viosim_three_tags>
      ${CMAKE_CURRENT_SOURCE_DIR}/examples/three_tag_visits.yaml)
  add_executable(test_viosim_helmet6 test_helmet6.cpp)
  target_link_libraries(test_viosim_helmet6 PRIVATE viosim_core)
  add_test(NAME viosim_helmet6 COMMAND $<TARGET_FILE:test_viosim_helmet6>
      ${CMAKE_CURRENT_SOURCE_DIR}/examples/helmet6.yaml ${CMAKE_CURRENT_SOURCE_DIR}/assets/textures)
  set_tests_properties(viosim_helmet6 PROPERTIES LABELS "unit;viosim;geometry")
  add_executable(test_viosim_calibration test_calibration.cpp)
  target_link_libraries(test_viosim_calibration PRIVATE viosim_core)
  add_test(NAME viosim_calibration COMMAND $<TARGET_FILE:test_viosim_calibration>
      ${CMAKE_CURRENT_SOURCE_DIR}/examples/b50_calib_fisheyes.txt ${CMAKE_CURRENT_SOURCE_DIR}/assets/textures)
  add_executable(test_viosim_imu_frame test_imu_frame.cpp)
  target_link_libraries(test_viosim_imu_frame PRIVATE viosim_core)
  add_test(NAME viosim_imu_frame COMMAND $<TARGET_FILE:test_viosim_imu_frame>
      ${CMAKE_CURRENT_SOURCE_DIR}/assets/textures)
  add_executable(test_viosim_figure8_forward test_figure8_forward.cpp)
  target_link_libraries(test_viosim_figure8_forward PRIVATE viosim_core)
  add_test(NAME viosim_figure8_forward COMMAND $<TARGET_FILE:test_viosim_figure8_forward>
      ${CMAKE_CURRENT_SOURCE_DIR}/examples/office_figure8_forward_3laps.yaml)
  add_executable(test_viosim_recovery test_recovery.cpp)
  target_link_libraries(test_viosim_recovery PRIVATE viosim_core)
  add_test(NAME viosim_recovery COMMAND $<TARGET_FILE:test_viosim_recovery>)
  set_tests_properties(viosim_recovery PROPERTIES LABELS "unit;viosim;geometry")
  add_executable(test_viosim_multilevel test_multilevel.cpp)
  target_link_libraries(test_viosim_multilevel PRIVATE viosim_core)
  add_test(NAME viosim_multilevel COMMAND $<TARGET_FILE:test_viosim_multilevel>)
  set_tests_properties(viosim_multilevel PROPERTIES LABELS "unit;viosim;geometry")
  add_executable(test_viosim_lab_room test_lab_room.cpp)
  target_link_libraries(test_viosim_lab_room PRIVATE viosim_core)
  add_test(NAME viosim_lab_room COMMAND $<TARGET_FILE:test_viosim_lab_room>
      ${CMAKE_CURRENT_SOURCE_DIR}/assets/textures)
  set_tests_properties(viosim_lab_room PROPERTIES LABELS "integration;viosim")
endif()

if(VIOSIM_BUILD_APPS)
  add_subdirectory(apps)
endif()

if(BUILD_TESTING AND VIOSIM_TEST_GPU)
  if(NOT VIOSIM_HAVE_GPU)
    message(FATAL_ERROR "VIOSIM_TEST_GPU requires the EGL/OpenGL renderer")
  endif()
  function(viosim_gpu_test name config)
    add_test(NAME viosim_gpu_${name} COMMAND test_viosim_${name}
      "${CMAKE_CURRENT_SOURCE_DIR}/examples/${config}" "${CMAKE_CURRENT_SOURCE_DIR}/assets/textures" gpu)
    set_tests_properties(viosim_gpu_${name} PROPERTIES LABELS "viosim;gpu" RUN_SERIAL TRUE)
  endfunction()
  viosim_gpu_test(office xvisio-fr-loop-walk.yaml)
  viosim_gpu_test(calibration b50_calib_fisheyes.txt)
  viosim_gpu_test(helmet6 helmet6.yaml)
  if(TARGET test_viosim_gpu_rays)
    add_test(NAME viosim_gpu_rays COMMAND test_viosim_gpu_rays "${CMAKE_CURRENT_SOURCE_DIR}/assets/textures")
    set_tests_properties(viosim_gpu_rays PROPERTIES LABELS "viosim;gpu" RUN_SERIAL TRUE)
  endif()
endif()
