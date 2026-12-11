# CMakeLists.txt for RemoteControl

set(CMAKE_CXX_STANDARD 23)

# Add module to include path
if(NOT TARGET LibHT::serialization)
  add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../../../../../../lib/libht/utility/serialization"
    "${CMAKE_CURRENT_BINARY_DIR}/remote-serialization")
endif()
target_link_libraries(xr PUBLIC LibHT::serialization)
target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})

# Auto-include source files
file(GLOB MODULE_REMOTECONTROL_SRC CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/*.cxx"
  "${CMAKE_CURRENT_LIST_DIR}/*.cc"
  "${CMAKE_CURRENT_LIST_DIR}/*.c"
  "${CMAKE_CURRENT_LIST_DIR}/Details/*.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/Details/DT7/*.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/Details/ET08A/*.cpp"
)

target_sources(xr PRIVATE ${MODULE_REMOTECONTROL_SRC})

# INTERFACE deps shell
get_filename_component(_MODULE_DIRNAME ${CMAKE_CURRENT_LIST_DIR} NAME)
set(_DEPS_TARGET "${_MODULE_DIRNAME}_deps")
add_library(${_DEPS_TARGET} INTERFACE)

# find_package(YourPkg REQUIRED COMPONENTS a b c)

# target_link_libraries(${_DEPS_TARGET} INTERFACE
#   # YourLibA
#   # YourLibB
# )

# target_compile_definitions(${_DEPS_TARGET} INTERFACE
#   # FOO=1
# )
# target_compile_options(${_DEPS_TARGET} INTERFACE
#   # -Wall
# )

# Register to global
set_property(GLOBAL APPEND PROPERTY XR_MODULE_DEPS ${_DEPS_TARGET})
