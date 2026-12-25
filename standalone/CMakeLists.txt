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
set_target_properties(${PROJECT_NAME} PROPERTIES OUTPUT_NAME "gtopt_dyn")
target_set_warnings(${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME} PRIVATE gtopt_stability::gtopt_stability)

# --version: gtopt_dyn's version and the `git describe` of this source
# tree, through gtopt's own GitRevision.cmake (refreshed on every build;
# the header is rewritten only when the revision changes).  Seeded at
# configure time for configure-only trees (the clang-tidy compile DB).
set(_stab_rev_dir "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(_stab_rev_header "${_stab_rev_dir}/stab_git_revision.hpp")
set(_stab_rev_cmd
    "${CMAKE_COMMAND}" "-DSOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}/.."
    "-DTEMPLATE=${CMAKE_CURRENT_LIST_DIR}/stab_git_revision.hpp.in"
    "-DOUTPUT=${_stab_rev_header}" -P
    "${GTOPT_STABILITY_GTOPT_DIR}/cmake_local/GitRevision.cmake")
add_custom_target(gtopt_stab_git_revision
  COMMAND ${_stab_rev_cmd}
  BYPRODUCTS "${_stab_rev_header}"
  COMMENT "Refreshing gtopt_dyn git revision"
  VERBATIM)
if(NOT EXISTS "${_stab_rev_header}")
  execute_process(COMMAND ${_stab_rev_cmd} COMMAND_ERROR_IS_FATAL ANY)
endif()
add_dependencies(${PROJECT_NAME} gtopt_stab_git_revision)
target_include_directories(${PROJECT_NAME} PRIVATE "${_stab_rev_dir}")
target_compile_definitions(
  ${PROJECT_NAME} PRIVATE GTOPT_STAB_VERSION="${GTOPT_STABILITY_VERSION}")

# CLI behaviour (exit codes, --version, stdout / stderr, SIGTERM, SIGPIPE):
# tools/test_stab_cli.py drives the built binary (stdlib only).
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND AND NOT CMAKE_CROSSCOMPILING)
  add_test(NAME gtopt_dyn.cli
           COMMAND "${Python3_EXECUTABLE}"
                   "${CMAKE_CURRENT_LIST_DIR}/../tools/test_stab_cli.py"
                   "$<TARGET_FILE:${PROJECT_NAME}>"
                   "${CMAKE_CURRENT_LIST_DIR}/../cases")
endif()
install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION bin)
