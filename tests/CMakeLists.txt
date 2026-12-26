# Host tests: cmake -S tests -B build && cmake --build build && ctest --test-dir build --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(fluxoino_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(GTest QUIET)
if(NOT GTest_FOUND)
  include(FetchContent)
  FetchContent_Declare(googletest URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

include(GoogleTest)
enable_testing()

# fluxoino_test(<name> <sketch> [compile definitions...])
# ctest runs each test in its own process: the sketches keep their state in globals, like on the board.
function(fluxoino_test name sketch)
  add_executable(${name} ${name}.cpp)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} fakes)
  target_compile_definitions(${name} PRIVATE SKETCH_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../${sketch}" ${ARGN})
  set_source_files_properties(${name}.cpp PROPERTIES OBJECT_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../${sketch})
  target_link_libraries(${name} PRIVATE GTest::gtest_main)
  if(NOT MSVC)
    target_compile_options(${name} PRIVATE -Wall -Wextra)
  endif()
  gtest_discover_tests(${name})
endfunction()

fluxoino_test(test_flow_monitor fluxoino/fluxoino.ino)
fluxoino_test(test_sketch_home_assistant fluxoino/fluxoino.ino)
fluxoino_test(test_sketch_credentials fluxoino/fluxoino.ino MQTT_USERNAME="test-user" MQTT_PASSWORD="test-password")
fluxoino_test(test_sketch_standalone fluxoino/fluxoino.ino USE_HOME_ASSISTANT=false)
fluxoino_test(test_wiring_sketch fluxoino_wiring_test/fluxoino_wiring_test.ino)
