cmake_minimum_required(VERSION 3.25)
project(bmi088_host_tests LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(LIBXR_SYSTEM None CACHE STRING "" FORCE)
set(LIBXR_DRIVER "" CACHE STRING "" FORCE)
set(LIBXR_NO_EIGEN OFF CACHE BOOL "" FORCE)
set(LIBXR_STATIC_BUILD ON CACHE BOOL "" FORCE)
set(LIBXR_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libxr"
    CACHE PATH "LibXR source checkout")
add_subdirectory("${LIBXR_SOURCE_DIR}" libxr SYSTEM)
add_subdirectory("${LIBXR_SOURCE_DIR}/../libht/utility/serialization" serialization)
find_package(GTest REQUIRED)
set(MODULES_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(bmi088_tests bmi088_tests.cpp ../BMI088.cpp
  "${MODULES_ROOT}/CanManager/tests/support/test_clock.cpp")
target_include_directories(bmi088_tests PRIVATE .. "${MODULES_ROOT}/CanManager"
  "${MODULES_ROOT}/DMMotor/tests" "${MODULES_ROOT}/CanManager/tests")
target_include_directories(bmi088_tests SYSTEM PRIVATE "${LIBXR_SOURCE_DIR}/../libht/lib/eigen")
target_link_libraries(bmi088_tests PRIVATE xr GTest::gtest_main LibHT::serialization)
target_compile_options(bmi088_tests PRIVATE -Wall -Wextra -Wpedantic -Werror
  -Wno-deprecated-copy -Wno-missing-field-initializers -Wno-unused-const-variable
  -include "${CMAKE_CURRENT_LIST_DIR}/no_threads.hpp")
enable_testing()
include(GoogleTest)
gtest_discover_tests(bmi088_tests)
