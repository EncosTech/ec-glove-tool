cmake_minimum_required(VERSION 3.28)
project(ec_glove_calibration_tool VERSION 2.2.1 LANGUAGES C CXX)

# ec-glove-tool combines the Core SDK, SOEM adapter, CLI and web interfaces.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(EC_GLOVE_BUILD_TESTING "Build unit tests" ON)
option(EC_GLOVE_BUILD_EXAMPLES "Build customer-facing examples" ON)

include(GNUInstallDirs)
include(cmake/ReleaseBuild.cmake)
if(WIN32)
  add_compile_definitions(WIN32_LEAN_AND_MEAN= NOMINMAX _WIN32_WINNT=0x0A00)
  # Reserve additional COFF sections for Pinocchio template instantiations.
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wa,-mbig-obj>)
endif()

find_package(Threads REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(ftxui 7.0.3 EXACT CONFIG QUIET HINTS "${CMAKE_CURRENT_SOURCE_DIR}/out/deps/install")
if(NOT ftxui_FOUND)
  message(FATAL_ERROR "FTXUI 7.0.3 is required; run scripts/build-static-deps.py or set ftxui_DIR to its static install")
endif()
foreach(_ftxui_target IN ITEMS ftxui::component ftxui::dom ftxui::screen)
  get_target_property(_ftxui_type ${_ftxui_target} TYPE)
  if(NOT _ftxui_type STREQUAL "STATIC_LIBRARY")
    message(FATAL_ERROR "${_ftxui_target} must be static")
  endif()
endforeach()
find_package(yaml-cpp REQUIRED)
# yaml-cpp >= 0.8 exports yaml-cpp::yaml-cpp; older exports plain yaml-cpp.
if(NOT TARGET yaml-cpp::yaml-cpp)
  add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
endif()
if(EC_GLOVE_PACKAGE_BUILD)
  find_package(pinocchio CONFIG REQUIRED)
  include(cmake/ValidateReleaseDeps.cmake)
endif()

# SOEM is a git submodule pinned to a known-good commit; it only carries C
# sources, so warning flags from this project do not apply to it.
if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/SOEM/CMakeLists.txt)
  message(FATAL_ERROR "SOEM submodule is missing; run: git submodule update --init --recursive")
endif()
# The glove exchanges 50 CAN-in-EtherCAT packets (700 B PDO) per direction per
# cycle; keep frame buffers comfortably above the SOEM defaults.
set(EC_MAXBUF 128 CACHE STRING "SOEM frame buffers per channel" FORCE)
set(EC_MAXEEPBITMAP 512 CACHE STRING "SOEM EEPROM bitmap cache size" FORCE)
add_subdirectory(thirdparty/SOEM)
if(WIN32)
  # Keep the pinned Windows backend, replacing its eager WinPcap import libraries.
  set_target_properties(soem PROPERTIES LINK_LIBRARIES "ws2_32;winmm" INTERFACE_LINK_LIBRARIES "ws2_32;winmm"
    INTERFACE_COMPILE_DEFINITIONS ""
    INTERFACE_COMPILE_OPTIONS "")
  get_target_property(_soem_definitions soem COMPILE_DEFINITIONS)
  list(FILTER _soem_definitions EXCLUDE REGEX "_UCRT")
  set_property(TARGET soem PROPERTY COMPILE_DEFINITIONS "${_soem_definitions}")
  target_sources(soem PRIVATE src/adapters/soem/windows_capture.cc)
  set_property(TARGET soem PROPERTY COMPILE_OPTIONS
    "$<$<COMPILE_LANGUAGE:C>:-std=c11;-include;${CMAKE_SOURCE_DIR}/src/adapters/soem/mingw_time.h>")
endif()

add_library(ec_glove_sockets INTERFACE)
target_include_directories(ec_glove_sockets INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/examples/stream_server)
if(WIN32)
  target_link_libraries(ec_glove_sockets INTERFACE ws2_32)
endif()

# cpp-httplib is vendored as a single header (see thirdparty/cpp-httplib/VERSION).
add_library(ec_glove_httplib INTERFACE)
target_include_directories(ec_glove_httplib SYSTEM INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/cpp-httplib)
target_link_libraries(ec_glove_httplib INTERFACE Threads::Threads ec_glove_sockets)

# Warning policy for first-party targets only.
add_library(ec_glove_warnings INTERFACE)
target_compile_options(ec_glove_warnings INTERFACE
  $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>)

# ---------------------------------------------------------------------------
# Core SDK submodule
# ---------------------------------------------------------------------------
set(EC_GLOVE_CORE_MODE "SOURCE" CACHE STRING "Core provider: SOURCE or SDK")
set_property(CACHE EC_GLOVE_CORE_MODE PROPERTY STRINGS SOURCE SDK)
if(EC_GLOVE_CORE_MODE STREQUAL "SOURCE")
  if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/ec_glove_core/CMakeLists.txt")
    message(FATAL_ERROR "Core source is missing; initialize src/ec_glove_core or set EC_GLOVE_CORE_MODE=SDK")
  endif()
  if(EC_GLOVE_BUILD_TESTING)
    set(EC_GLOVE_CORE_BUILD_TESTING ON CACHE BOOL "" FORCE)
  endif()
  set(EC_GLOVE_DEV_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/config")
  add_subdirectory(src/ec_glove_core)
  set(EC_GLOVE_CORE_RESOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/ec_glove_core/resources")
elseif(EC_GLOVE_CORE_MODE STREQUAL "SDK")
  find_package(ec_glove_core ${PROJECT_VERSION} CONFIG REQUIRED)
  add_library(ec_glove_core ALIAS ec_glove_core::ec_glove_core)
  get_filename_component(_ec_glove_sdk_prefix "${ec_glove_core_DIR}/../../.." ABSOLUTE)
  set(EC_GLOVE_CORE_RESOURCE_DIR "${_ec_glove_sdk_prefix}/share/ec_glove/resources" CACHE PATH "Core SDK resources directory")
  if(NOT IS_DIRECTORY "${EC_GLOVE_CORE_RESOURCE_DIR}")
    message(FATAL_ERROR "Core SDK resources not found; set EC_GLOVE_CORE_RESOURCE_DIR")
  endif()
else()
  message(FATAL_ERROR "EC_GLOVE_CORE_MODE must be SOURCE or SDK")
endif()
add_subdirectory(src/adapters/soem)

# ---------------------------------------------------------------------------
# Web layer: calibration sessions + HTTP helpers for the two web UIs.
# ---------------------------------------------------------------------------
add_library(ec_glove_web STATIC
  src/web/discovery_routes.cc
  src/web/encoder_session.cc
  src/web/http_common.cc
  src/web/pose_session.cc
  src/web/v2_calibration.cc
  src/web/viz_routes.cc
)
target_link_libraries(ec_glove_web
  PUBLIC ec_glove_core ec_glove_soem_adapter
  PRIVATE ec_glove_warnings ec_glove_httplib nlohmann_json::nlohmann_json Eigen3::Eigen
          yaml-cpp::yaml-cpp)
target_include_directories(ec_glove_web PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

# Data acquisition, coherent snapshots and client transport, independent of TUI.
add_library(ec_glove_stream STATIC
  src/stream/data.cc src/stream/network.cc src/stream/source.cc src/stream/session.cc)
target_link_libraries(ec_glove_stream PUBLIC ec_glove_sockets ec_glove_core ec_glove_soem_adapter nlohmann_json::nlohmann_json
  PRIVATE ec_glove_warnings Threads::Threads)
target_include_directories(ec_glove_stream PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)

# ---------------------------------------------------------------------------
# The single tool binary.
# ---------------------------------------------------------------------------
add_executable(ec-glove-tool
  apps/main.cc
  apps/scan.cc
  apps/monitor.cc
  apps/check.cc
  apps/stream.cc
  apps/calibrate_encoder.cc
  apps/calibrate_pose.cc
)
target_link_libraries(ec-glove-tool
  PRIVATE ec_glove_core ec_glove_soem_adapter ec_glove_web ec_glove_stream ec_glove_warnings
          ftxui::component ftxui::dom ftxui::screen
          ec_glove_httplib nlohmann_json::nlohmann_json)
target_include_directories(ec-glove-tool PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/apps ${CMAKE_CURRENT_SOURCE_DIR}/src)
if(EC_GLOVE_PACKAGE_BUILD AND NOT WIN32)
  target_link_options(ec-glove-tool PRIVATE "LINKER:--exclude-libs,ALL")
endif()

# ---------------------------------------------------------------------------
# Resources: web assets live here; URDFs + default calibrations come from the
# ec_glove_core submodule. Both are merged into one build-tree resources/ dir
# (the core resolves $EC_GLOVE_RESOURCE_DIR -> <exe>/resources -> install
# fallback share/ec_glove/resources).
# ---------------------------------------------------------------------------
add_custom_target(sync_resources ALL
  # Remove the retired model from existing build trees as well as fresh builds.
  COMMAND ${CMAKE_COMMAND} -E rm -rf
    ${CMAKE_CURRENT_BINARY_DIR}/resources/robot_description/v2_medium
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_CURRENT_SOURCE_DIR}/resources ${CMAKE_CURRENT_BINARY_DIR}/resources
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    "${EC_GLOVE_CORE_RESOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/resources"
  COMMENT "Syncing resources into the build tree")

# ---------------------------------------------------------------------------
# Tests live in the ec_glove_core repo; they register here through
# add_subdirectory when EC_GLOVE_BUILD_TESTING is ON.
# ---------------------------------------------------------------------------
if(EC_GLOVE_BUILD_TESTING)
  include(CTest)
  enable_testing()
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME ec_glove_stream_receiver_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/stream_receiver_test.py)
    add_test(NAME ec_glove_stream_tui_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/stream_tui_test.py $<TARGET_FILE:ec-glove-tool>)
    set_tests_properties(ec_glove_stream_tui_test PROPERTIES TIMEOUT 15)
    if(NOT WIN32)
      add_test(NAME ec_glove_package_maintainers_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/package_maintainers_test.py)
    endif()
    add_test(NAME ec_glove_v2_resources_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/v2_resources_test.py)
    add_test(NAME ec_glove_pose_setup_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/pose_setup_test.py
        $<TARGET_FILE:ec-glove-tool> ${CMAKE_BINARY_DIR}/resources)
  endif()
  find_package(GTest REQUIRED)
  add_executable(ec_glove_check_test tests/check_test.cc)
  target_include_directories(ec_glove_check_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(ec_glove_check_test PRIVATE ec_glove_core ec_glove_warnings GTest::gtest_main)
  add_test(NAME ec_glove_check_test COMMAND ec_glove_check_test)
  add_executable(ec_glove_stream_test tests/stream_test.cc)
  target_link_libraries(ec_glove_stream_test PRIVATE ec_glove_stream ec_glove_warnings GTest::gtest_main)
  add_test(NAME ec_glove_stream_test COMMAND ec_glove_stream_test)
  set_tests_properties(ec_glove_stream_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "EC_GLOVE_RESOURCE_DIR=${CMAKE_BINARY_DIR}/resources;EC_GLOVE_CONFIG_DIR=${CMAKE_BINARY_DIR}/empty-stream-config")
  if(TARGET ec_glove_core::internal)
    find_package(pinocchio CONFIG REQUIRED)
    add_executable(ec_glove_v2_kinematics_test tests/v2_kinematics_test.cc)
    target_include_directories(ec_glove_v2_kinematics_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(ec_glove_v2_kinematics_test PRIVATE ec_glove_web ec_glove_core::internal
      Eigen3::Eigen pinocchio::pinocchio yaml-cpp::yaml-cpp GTest::gtest_main ec_glove_warnings)
    target_compile_definitions(ec_glove_v2_kinematics_test PRIVATE TEST_RESOURCE_ROOT="${CMAKE_BINARY_DIR}/resources")
    add_test(NAME ec_glove_v2_kinematics_test COMMAND ec_glove_v2_kinematics_test)
    set_tests_properties(ec_glove_v2_kinematics_test PROPERTIES ENVIRONMENT "EC_GLOVE_RESOURCE_DIR=${CMAKE_BINARY_DIR}/resources")
  endif()
  add_executable(ec_glove_viz_routes_test tests/viz_routes_test.cc tests/discovery_routes_test.cc)
  target_link_libraries(ec_glove_viz_routes_test PRIVATE ec_glove_web ec_glove_httplib
    nlohmann_json::nlohmann_json GTest::gtest_main ec_glove_warnings)
  target_include_directories(ec_glove_viz_routes_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_compile_definitions(ec_glove_viz_routes_test PRIVATE TEST_RESOURCE_ROOT="${CMAKE_BINARY_DIR}/resources")
  add_test(NAME ec_glove_viz_routes_test COMMAND ec_glove_viz_routes_test)
  set_tests_properties(ec_glove_viz_routes_test PROPERTIES
    ENVIRONMENT "EC_GLOVE_RESOURCE_DIR=${CMAKE_BINARY_DIR}/resources;EC_GLOVE_CONFIG_DIR=${CMAKE_BINARY_DIR}/empty-viz-config")
endif()

# ---------------------------------------------------------------------------
# Customer-facing examples: minimal programs written against the shipped API
# surface (include/ec_glove + the SOEM adapter) — they double as the "does the
# curated API actually work" check.
# ---------------------------------------------------------------------------
if(EC_GLOVE_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

# ---------------------------------------------------------------------------
# Install.
# ---------------------------------------------------------------------------
if(EC_GLOVE_CORE_MODE STREQUAL "SDK")
  get_target_property(_ec_glove_core_type ec_glove_core::ec_glove_core TYPE)
  if(_ec_glove_core_type STREQUAL "SHARED_LIBRARY")
    if(CMAKE_VERSION VERSION_LESS 3.21)
      message(FATAL_ERROR "Shared Core SDK mode requires CMake 3.21 or newer")
    endif()
    if(WIN32)
      install(IMPORTED_RUNTIME_ARTIFACTS ec_glove_core::ec_glove_core RUNTIME DESTINATION . COMPONENT windows_tool)
      if(EC_GLOVE_BUILD_EXAMPLES)
        install(IMPORTED_RUNTIME_ARTIFACTS ec_glove_core::ec_glove_core RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT tool)
      endif()
    else()
      install(IMPORTED_RUNTIME_ARTIFACTS ec_glove_core::ec_glove_core LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT tool)
      file(RELATIVE_PATH _ec_glove_lib_from_bin "${CMAKE_INSTALL_FULL_BINDIR}" "${CMAKE_INSTALL_FULL_LIBDIR}")
      if(APPLE)
        set_property(TARGET ec-glove-tool APPEND PROPERTY INSTALL_RPATH "@loader_path/${_ec_glove_lib_from_bin}")
      else()
        set_property(TARGET ec-glove-tool APPEND PROPERTY INSTALL_RPATH "$ORIGIN/${_ec_glove_lib_from_bin}")
      endif()
      if(EC_GLOVE_BUILD_EXAMPLES)
        get_target_property(_ec_glove_tool_rpath ec-glove-tool INSTALL_RPATH)
        set_property(TARGET ec_glove_example_read_angles ec_glove_example_landmarks APPEND PROPERTY INSTALL_RPATH "${_ec_glove_tool_rpath}")
      endif()
    endif()
  endif()
endif()
if(WIN32)
  enable_language(RC)
  target_sources(ec-glove-tool PRIVATE packaging/windows.rc)
  target_link_options(ec-glove-tool PRIVATE -municode)
  install(TARGETS ec-glove-tool RUNTIME DESTINATION . COMPONENT windows_tool)
  install(DIRECTORY resources/ "${EC_GLOVE_CORE_RESOURCE_DIR}/" DESTINATION resources COMPONENT windows_tool)
  if(EC_GLOVE_PACKAGE_BUILD)
    include(cmake/WindowsPackaging.cmake)
  endif()
else()
  install(TARGETS ec-glove-tool RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT tool)
  install(DIRECTORY resources/robot_description/ DESTINATION ${CMAKE_INSTALL_DATADIR}/ec_glove/resources/robot_description COMPONENT core)
  install(DIRECTORY resources/calibration/ DESTINATION ${CMAKE_INSTALL_DATADIR}/ec_glove/resources/calibration COMPONENT core)
  if(EC_GLOVE_CORE_MODE STREQUAL "SDK")
    install(DIRECTORY "${EC_GLOVE_CORE_RESOURCE_DIR}/" DESTINATION "${CMAKE_INSTALL_DATADIR}/ec_glove/resources" COMPONENT core)
  endif()
  install(DIRECTORY resources/web/ DESTINATION ${CMAKE_INSTALL_DATADIR}/ec_glove/resources/web COMPONENT tool)
  install(FILES docs/stream-client.md DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool COMPONENT tool)
  install(FILES examples/receive_stream.py DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/ec-glove-tool/examples COMPONENT tool)
  include(cmake/SDKTransport.cmake)
  if(EC_GLOVE_PACKAGE_BUILD)
    include(cmake/DebianPackaging.cmake)
  endif()
endif()

# ---------------------------------------------------------------------------
# Quality gates: formatting and lint cover every first-party source file.
# ---------------------------------------------------------------------------
file(GLOB_RECURSE EC_GLOVE_ALL_SOURCES CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/src/*.h
  ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/apps/*.h
  ${CMAKE_CURRENT_SOURCE_DIR}/apps/*.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/examples/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/examples/*.h
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/tests/*.h)
# src/ec_glove_core is a submodule with its own format/lint gates; keep it out
# of this repo's sweep (the src/* globs above would otherwise pick it up).
list(FILTER EC_GLOVE_ALL_SOURCES EXCLUDE REGEX "/src/ec_glove_core/")

find_program(CLANG_FORMAT_EXECUTABLE clang-format)
if(CLANG_FORMAT_EXECUTABLE)
  add_custom_target(format-check
    COMMAND ${CLANG_FORMAT_EXECUTABLE} --dry-run --Werror ${EC_GLOVE_ALL_SOURCES}
    COMMENT "Checking C++ formatting")
  add_custom_target(format-fix
    COMMAND ${CLANG_FORMAT_EXECUTABLE} -i ${EC_GLOVE_ALL_SOURCES}
    COMMENT "Applying clang-format")
else()
  add_custom_target(format-check
    COMMAND ${CMAKE_COMMAND} -E echo "clang-format not found" && ${CMAKE_COMMAND} -E false)
endif()

find_program(CLANG_TIDY_EXECUTABLE clang-tidy)
if(CLANG_TIDY_EXECUTABLE)
  set(_lint_sources ${EC_GLOVE_ALL_SOURCES})
  list(FILTER _lint_sources INCLUDE REGEX "\\.cc$")
  if(NOT WIN32)
    list(FILTER _lint_sources EXCLUDE REGEX "/windows_capture.cc$")
  endif()
  add_custom_target(lint
    COMMAND ${CLANG_TIDY_EXECUTABLE} -p ${CMAKE_BINARY_DIR}
      ${_lint_sources}
    COMMENT "Running clang-tidy")
else()
  add_custom_target(lint
    COMMAND ${CMAKE_COMMAND} -E echo "clang-tidy not found" && ${CMAKE_COMMAND} -E false)
endif()
