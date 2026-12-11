cmake_minimum_required(VERSION 3.22)
project(remote_control_host_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(APPLE)
  set(LIBXR_SYSTEM None CACHE STRING "" FORCE)
else()
  set(LIBXR_SYSTEM Linux CACHE STRING "" FORCE)
endif()
set(LIBXR_DRIVER "" CACHE STRING "" FORCE)
set(LIBXR_NO_EIGEN ON CACHE BOOL "" FORCE)
set(LIBXR_STATIC_BUILD ON CACHE BOOL "" FORCE)

set(LIBXR_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libxr"
    CACHE PATH "LibXR source directory")
add_subdirectory("${LIBXR_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/libxr")
# 主机系统实现需要时基，不引入与串口测试无关的硬件驱动依赖。
target_sources(xr PRIVATE "${LIBXR_SOURCE_DIR}/driver/linux/linux_timebase.cpp")
target_include_directories(xr PUBLIC "${LIBXR_SOURCE_DIR}/driver/linux")
if(APPLE)
  target_sources(xr PRIVATE apple_timebase_support.cpp)
endif()

add_subdirectory("${LIBXR_SOURCE_DIR}/../libht/utility/serialization" serialization)
target_link_libraries(xr PUBLIC LibHT::serialization)

find_package(GTest REQUIRED)
find_package(Threads REQUIRED)
if(NOT APPLE)
  add_executable(remote_control_tests remote_control_tests.cpp ../Details/DT7/DT7.cpp)
  target_include_directories(remote_control_tests PRIVATE "${CMAKE_CURRENT_LIST_DIR}/..")
  target_link_libraries(remote_control_tests PRIVATE xr GTest::gtest_main Threads::Threads)
  target_compile_options(remote_control_tests PRIVATE -Wall -Wextra -Wpedantic -Werror -Wno-missing-field-initializers)
else()
  message(STATUS "RemoteControl threaded receive tests require Linux; decoder tests only on macOS")
endif()

add_executable(dt7_tests dt7_tests.cpp ../Details/DT7/DT7.cpp)
target_include_directories(dt7_tests PRIVATE "${CMAKE_CURRENT_LIST_DIR}/..")
target_link_libraries(dt7_tests PRIVATE xr GTest::gtest_main)
target_compile_options(dt7_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(et08a_tests
  et08a_tests.cpp
  ../Details/ET08A/ET08A.cpp)
target_include_directories(et08a_tests PRIVATE "${CMAKE_CURRENT_LIST_DIR}/..")
target_link_libraries(et08a_tests PRIVATE xr GTest::gtest_main)
target_compile_options(et08a_tests PRIVATE -Wall -Wextra -Wpedantic -Werror -Wno-missing-field-initializers)

enable_testing()
include(GoogleTest)
if(TARGET remote_control_tests)
  gtest_discover_tests(remote_control_tests PROPERTIES TIMEOUT 10)
endif()
gtest_discover_tests(dt7_tests)
gtest_discover_tests(et08a_tests PROPERTIES TIMEOUT 10)
