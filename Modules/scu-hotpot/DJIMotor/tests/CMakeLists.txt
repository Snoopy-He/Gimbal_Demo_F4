cmake_minimum_required(VERSION 3.22)

project(dji_motor_host_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(LIBXR_SYSTEM None CACHE STRING "" FORCE)
set(LIBXR_DRIVER "" CACHE STRING "" FORCE)
set(LIBXR_NO_EIGEN ON CACHE BOOL "" FORCE)
set(LIBXR_STATIC_BUILD ON CACHE BOOL "" FORCE)

set(DJIMOTOR_MODULE_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(MODULES_ROOT "${DJIMOTOR_MODULE_ROOT}/..")
set(LIBXR_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libxr"
    CACHE PATH "LibXR source checkout")

add_subdirectory("${LIBXR_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/libxr")
add_subdirectory("${LIBXR_SOURCE_DIR}/../libht/utility/serialization" serialization)

find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

add_executable(dji_motor_tests
  "${DJIMOTOR_MODULE_ROOT}/DJIMotor.cpp"
  dji_motor_construction_tests.cpp
  dji_motor_command_tests.cpp
  dji_motor_feedback_tests.cpp
  support/test_clock.cpp)
target_include_directories(dji_motor_tests PRIVATE
  "${DJIMOTOR_MODULE_ROOT}"
  "${MODULES_ROOT}/CanManager"
  "${CMAKE_CURRENT_LIST_DIR}")
target_link_libraries(dji_motor_tests PRIVATE
  xr GTest::gtest GTest::gtest_main Threads::Threads LibHT::serialization)
target_compile_options(dji_motor_tests PRIVATE
  -Wall -Wextra -Wpedantic -Werror -Wno-deprecated-copy
  -Wno-missing-field-initializers)

enable_testing()
include(GoogleTest)
gtest_discover_tests(dji_motor_tests)
