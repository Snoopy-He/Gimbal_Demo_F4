# CMakeLists.txt for BMI088

# Add module to include path
if(NOT TARGET LibHT::serialization)
  add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../../../../../../../lib/libht/utility/serialization"
    "${CMAKE_CURRENT_BINARY_DIR}/bmi088-serialization")
endif()
target_link_libraries(xr PUBLIC LibHT::serialization)
target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})

# Auto-include source files
file(GLOB MODULE_BMI088_SRC
    "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/*.c"
)

target_sources(xr PRIVATE ${MODULE_BMI088_SRC})
