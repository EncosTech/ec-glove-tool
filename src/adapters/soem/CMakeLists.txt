# SOEM 主站适配器(GPLv3 示例代码,见 soem_master.h 头部许可说明)。
#
# 两种构建方式:
#   1. 主构建:add_subdirectory(src/adapters/soem) —— soem / ec_glove_core 目标已存在;
#   2. 独立构建(客户侧):
#        cmake -B build -DEC_GLOVE_SDK_ROOT=<SDK 包根目录> -DSOEM_ROOT=<SOEM 源树>
#      SDK 包根目录下需有 include/ 与 lib/libec_glove_core.a。
cmake_minimum_required(VERSION 3.16)
project(ec_glove_soem_adapter LANGUAGES C CXX)

if(NOT TARGET soem)
  set(SOEM_ROOT "" CACHE PATH "SOEM source tree")
  if(NOT SOEM_ROOT OR NOT EXISTS ${SOEM_ROOT}/CMakeLists.txt)
    message(FATAL_ERROR "SOEM target not provided; set SOEM_ROOT to the SOEM source tree")
  endif()
  # 与主构建一致的 PDO 缓冲区上限(50 路 CAN-in-EtherCAT 包,700 B/向/周期)。
  set(EC_MAXBUF 128 CACHE STRING "SOEM frame buffers per channel" FORCE)
  set(EC_MAXEEPBITMAP 512 CACHE STRING "SOEM EEPROM bitmap cache size" FORCE)
  add_subdirectory(${SOEM_ROOT} ${CMAKE_BINARY_DIR}/soem)
  set(_ec_glove_soem_include ${SOEM_ROOT}/include)
else()
  set(_ec_glove_soem_include ${CMAKE_CURRENT_SOURCE_DIR}/../../../thirdparty/SOEM/include)
endif()

if(NOT TARGET ec_glove_core)
  set(EC_GLOVE_SDK_ROOT "" CACHE PATH "EcGlove SDK package root (include/ + lib/)")
  if(NOT EC_GLOVE_SDK_ROOT OR NOT EXISTS ${EC_GLOVE_SDK_ROOT}/lib/libec_glove_core.a)
    message(FATAL_ERROR "ec_glove_core target not provided; set EC_GLOVE_SDK_ROOT to the SDK package root")
  endif()
  add_library(ec_glove_core STATIC IMPORTED GLOBAL)
  set_target_properties(ec_glove_core PROPERTIES
    IMPORTED_LOCATION ${EC_GLOVE_SDK_ROOT}/lib/libec_glove_core.a
    INTERFACE_INCLUDE_DIRECTORIES ${EC_GLOVE_SDK_ROOT}/include)
  find_package(Threads REQUIRED)
  target_link_libraries(ec_glove_core INTERFACE Threads::Threads)
endif()

add_library(ec_glove_soem_adapter STATIC soem_master.cc)
target_include_directories(ec_glove_soem_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ec_glove/soem>)
target_link_libraries(ec_glove_soem_adapter PUBLIC ec_glove_core PRIVATE soem)
# SOEM 头文件是 C99,会触发 -Wpedantic;保持在警告作用域之外。
target_include_directories(ec_glove_soem_adapter SYSTEM PRIVATE ${_ec_glove_soem_include})
if(TARGET ec_glove_warnings)
  target_link_libraries(ec_glove_soem_adapter PRIVATE $<BUILD_INTERFACE:ec_glove_warnings>)
endif()

if(WIN32)
  target_link_libraries(ec_glove_soem_adapter PRIVATE iphlpapi)
endif()
