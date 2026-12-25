cmake_minimum_required(VERSION 3.31.6)
project(gtopt_stabilityTests LANGUAGES CXX)

if(NOT TARGET gtopt_stability::gtopt_stability)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/.. ${CMAKE_BINARY_DIR}/gtopt_stability)
endif()

# gtopt's CMake modules, from the checkout the library resolved
# (gtopt.lock); CPMAddPackage is already defined by the library
list(APPEND CMAKE_MODULE_PATH "${GTOPT_STABILITY_GTOPT_DIR}/cmake_local"
     "${GTOPT_STABILITY_GTOPT_DIR}/cmake")
include(CxxStandard)
include(BuildTypeDefault)
include(CompilerWarnings)

if(NOT TARGET doctest::doctest)
  CPMAddPackage(
    NAME doctest
    GITHUB_REPOSITORY doctest/doctest
    VERSION 2.5.0
    DOWNLOAD_ONLY YES
  )
  add_library(doctest::doctest INTERFACE IMPORTED)
  target_include_directories(doctest::doctest INTERFACE "${doctest_SOURCE_DIR}")
  target_compile_definitions(doctest::doctest INTERFACE "DOCTEST_COUNTER=__COUNTER__")
endif()

file(GLOB sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/source/*.cpp")
add_executable(${PROJECT_NAME} ${sources})
target_set_warnings(${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME} PRIVATE doctest::doctest
                                              gtopt_stability::gtopt_stability)
# The oracle e2e (test_oracle.cpp) runs the built gtopt_oracle on the
# example case when this build has the target (the all/ super-project;
# a tests-only configure skips it).
if(TARGET gtopt_oracle)
  target_compile_definitions(
    ${PROJECT_NAME}
    PRIVATE GTOPT_DYN_ORACLE_BIN="$<TARGET_FILE:gtopt_oracle>")
endif()
# Cases and reference trajectories are read from the source tree.
target_compile_definitions(
  ${PROJECT_NAME}
  PRIVATE GTOPT_DYN_CASES_DIR="${CMAKE_CURRENT_LIST_DIR}/../cases"
          GTOPT_DYN_SCHEMA_FILE="${CMAKE_CURRENT_LIST_DIR}/../schema/registry.json"
          GTOPT_DYN_GOLDEN_MODELS="${CMAKE_CURRENT_LIST_DIR}/source/models_golden.json"
          GTOPT_DYN_LIBRARY_DIR="${CMAKE_CURRENT_LIST_DIR}/../library/models"
          # gtopt's shared merge_by_uid fixture (the lock's source)
          GTOPT_DYN_GTOPT_FIXTURES_DIR="${GTOPT_STABILITY_GTOPT_DIR}/test/fixtures")

enable_testing()
add_test(NAME gtopt_stabilityTests COMMAND ${PROJECT_NAME})

# Lint of the test sources: no unwrap (.error() / .value() / *x) in a
# lazily built doctest message (tools/check_test_patterns.py, stdlib only).
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME check_test_patterns
           COMMAND "${Python3_EXECUTABLE}"
                   "${CMAKE_CURRENT_LIST_DIR}/../tools/check_test_patterns.py"
                   "${CMAKE_CURRENT_LIST_DIR}/source")
endif()

# A minimal C client of the oracle plugin (C99, gtopt's oracle_plugin.h
# alone, dlopen): docs/stability-env.md §8.
if(TARGET gtopt_oracle_stability)
  include(CheckLanguage)
  check_language(C)
  if(CMAKE_C_COMPILER)
    enable_language(C)
    add_executable(oracle_c_client
                   "${CMAKE_CURRENT_LIST_DIR}/c_client/oracle_c_client.c")
    set_target_properties(oracle_c_client PROPERTIES C_STANDARD 99
                                                     C_STANDARD_REQUIRED ON)
    target_include_directories(oracle_c_client
                               PRIVATE "${GTOPT_STABILITY_GTOPT_DIR}/include")
    target_link_libraries(oracle_c_client PRIVATE ${CMAKE_DL_LIBS} m)
    add_dependencies(oracle_c_client gtopt_oracle_stability)
    add_dependencies(${PROJECT_NAME} oracle_c_client gtopt_oracle_stability)
    add_test(NAME oracle_c_client
             COMMAND oracle_c_client $<TARGET_FILE:gtopt_oracle_stability>
                     "${CMAKE_CURRENT_LIST_DIR}/../cases/kundur_k2a/k2a.json"
                     "${CMAKE_CURRENT_LIST_DIR}/../cases/kundur_edac/k2a_edac.dyn.json")
  endif()
endif()
