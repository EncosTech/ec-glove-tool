cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(ec_glove_stream_servers LANGUAGES CXX)
  include(CTest)
endif()

foreach(_server IN ITEMS tcp_server udp_server)
  add_executable(${_server} ${_server}.cpp)
  set_target_properties(${_server} PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
  if(WIN32)
    target_link_libraries(${_server} PRIVATE ws2_32)
    target_compile_definitions(${_server} PRIVATE NOMINMAX _WIN32_WINNT=0x0A00)
  endif()
  if(TARGET ec_glove_warnings)
    target_link_libraries(${_server} PRIVATE ec_glove_warnings)
  else()
    target_compile_options(${_server} PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
endforeach()
# These receivers are distributed as source only: no install(TARGETS).

if((CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND BUILD_TESTING) OR EC_GLOVE_BUILD_TESTING)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/stream_server_test.py")
    add_test(NAME ec_glove_stream_server_test
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tests/stream_server_test.py
        $<TARGET_FILE:tcp_server> $<TARGET_FILE:udp_server>)
    set_tests_properties(ec_glove_stream_server_test PROPERTIES TIMEOUT 30)
  endif()
endif()
