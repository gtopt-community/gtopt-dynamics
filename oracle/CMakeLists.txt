cmake_minimum_required(VERSION 3.31.6)
project(gtopt_stabilityOracle LANGUAGES CXX)

if(NOT TARGET gtopt_stability::gtopt_stability)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/.. ${CMAKE_BINARY_DIR}/gtopt_stability)
endif()

# gtopt's CMake modules, from the checkout the library resolved (gtopt.lock)
list(APPEND CMAKE_MODULE_PATH "${GTOPT_STABILITY_GTOPT_DIR}/cmake_local"
     "${GTOPT_STABILITY_GTOPT_DIR}/cmake")
include(CxxStandard)
include(BuildTypeDefault)
include(CompilerWarnings)

add_executable(gtopt_oracle ${CMAKE_CURRENT_SOURCE_DIR}/source/main.cpp)
target_set_warnings(gtopt_oracle)
target_link_libraries(gtopt_oracle PRIVATE gtopt_stability::gtopt_stability)
install(TARGETS gtopt_oracle RUNTIME DESTINATION bin)
