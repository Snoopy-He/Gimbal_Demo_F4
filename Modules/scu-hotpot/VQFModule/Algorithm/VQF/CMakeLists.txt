add_library(VQF INTERFACE)

target_include_directories(VQF INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_compile_features(VQF INTERFACE cxx_std_23)

set_property(GLOBAL APPEND PROPERTY XR_MODULE_DEPS VQF)
