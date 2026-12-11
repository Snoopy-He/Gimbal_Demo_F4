cmake_minimum_required(VERSION 3.22)

project(vqf_module_host_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(LIBXR_SYSTEM None CACHE STRING "" FORCE)
set(LIBXR_DRIVER "" CACHE STRING "" FORCE)
set(LIBXR_NO_EIGEN OFF CACHE BOOL "" FORCE)
set(LIBXR_STATIC_BUILD ON CACHE BOOL "" FORCE)

set(VQF_MODULE_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(LIBXR_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../../../../lib/libxr"
    CACHE PATH "LibXR source directory")

add_subdirectory("${LIBXR_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/libxr")
include("${VQF_MODULE_ROOT}/CMakeLists.txt")

add_executable(vqf_module_tests vqf_module_tests.cpp)
target_include_directories(vqf_module_tests PRIVATE "${VQF_MODULE_ROOT}")
find_package(Threads REQUIRED)
target_link_libraries(vqf_module_tests PRIVATE xr VQFAlgorithm Threads::Threads)
target_compile_options(vqf_module_tests PRIVATE
  -Wall -Wextra -Wpedantic -Werror -Wno-deprecated-copy
  -Wno-missing-field-initializers)

enable_testing()
add_test(NAME vqf_module_tests COMMAND vqf_module_tests)
