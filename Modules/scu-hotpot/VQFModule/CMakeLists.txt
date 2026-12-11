# CMakeLists.txt for the self-contained online VQF module.

target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})

add_library(VQFAlgorithm INTERFACE)
target_include_directories(VQFAlgorithm INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/Algorithm/VQF)
target_compile_features(VQFAlgorithm INTERFACE cxx_std_23)

get_filename_component(_MODULE_DIRNAME ${CMAKE_CURRENT_LIST_DIR} NAME)
set(_DEPS_TARGET "${_MODULE_DIRNAME}_deps")
add_library(${_DEPS_TARGET} INTERFACE)
target_link_libraries(${_DEPS_TARGET} INTERFACE VQFAlgorithm)
set_property(GLOBAL APPEND PROPERTY XR_MODULE_DEPS ${_DEPS_TARGET})
