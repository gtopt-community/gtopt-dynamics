cmake_minimum_required(VERSION 3.31.6)
project(gtopt_stabilityStandalone LANGUAGES CXX)

if(NOT TARGET gtopt_stability::gtopt_stability)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/.. ${CMAKE_BINARY_DIR}/gtopt_stability)
endif()

# gtopt's CMake modules, from the checkout the library resolved (gtopt.lock)
list(APPEND CMAKE_MODULE_PATH "${GTOPT_STABILITY_GTOPT_DIR}/cmake_local"
     "${GTOPT_STABILITY_GTOPT_DIR}/cmake")
include(CxxStandard)
include(BuildTypeDefault)
include(CompilerWarnings)

file(GLOB sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/source/*.cpp")
add_executable(${PROJECT_NAME} ${sources})
set_target_properties(${PROJECT_NAME} PROPERTIES OUTPUT_NAME "gtopt_stab")
target_set_warnings(${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME} PRIVATE gtopt_stability::gtopt_stability)
install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION bin)
