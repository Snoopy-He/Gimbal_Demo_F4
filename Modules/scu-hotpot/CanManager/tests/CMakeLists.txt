cmake_minimum_required(VERSION 3.22)

project(can_manager_host_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(LIBXR_SYSTEM None CACHE STRING "" FORCE)
set(LIBXR_DRIVER "" CACHE STRING "" FORCE)
set(LIBXR_NO_EIGEN ON CACHE BOOL "" FORCE)
set(LIBXR_STATIC_BUILD ON CACHE BOOL "" FORCE)

set(CANMANAGER_MODULE_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(LIBXR_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libxr"
    CACHE PATH "LibXR source checkout")

add_subdirectory("${LIBXR_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/libxr")
add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libht/utility/serialization"
  serialization)

find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

add_executable(can_manager_tests
  can_manager_tests.cpp
  command_slot_tests.cpp
  can_manager_construction_tests.cpp
  can_manager_framing_tests.cpp
  can_manager_receive_tests.cpp
  can_manager_busoff_tests.cpp
  support/test_clock.cpp)
target_include_directories(can_manager_tests PRIVATE
  "${CANMANAGER_MODULE_ROOT}"
  "${CMAKE_CURRENT_LIST_DIR}")
target_link_libraries(can_manager_tests PRIVATE
  xr GTest::gtest GTest::gtest_main Threads::Threads LibHT::serialization)
target_compile_options(can_manager_tests PRIVATE
  -Wall -Wextra -Wpedantic -Werror -Wno-deprecated-copy
  -Wno-missing-field-initializers)

enable_testing()
include(GoogleTest)
gtest_discover_tests(can_manager_tests)

set(MODULES_ROOT "${CANMANAGER_MODULE_ROOT}/..")

add_executable(can_motor_manager_integration_tests
  motor_manager_integration_tests.cpp
  "${MODULES_ROOT}/DJIMotor/DJIMotor.cpp"
  "${MODULES_ROOT}/DMMotor/DMMotor.cpp"
  support/test_clock.cpp)
target_include_directories(can_motor_manager_integration_tests PRIVATE
  "${CANMANAGER_MODULE_ROOT}"
  "${CMAKE_CURRENT_LIST_DIR}"
  "${MODULES_ROOT}/DJIMotor"
  "${MODULES_ROOT}/DJIMotor/tests"
  "${MODULES_ROOT}/DMMotor")
target_link_libraries(can_motor_manager_integration_tests PRIVATE
  xr GTest::gtest GTest::gtest_main Threads::Threads LibHT::serialization)
target_compile_options(can_motor_manager_integration_tests PRIVATE
  -Wall -Wextra -Wpedantic -Werror -Wno-deprecated-copy
  -Wno-missing-field-initializers)

gtest_discover_tests(can_motor_manager_integration_tests)
