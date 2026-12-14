cmake_minimum_required(VERSION 3.31.6)

# Unified entry point (same convention as gtopt):
#   cmake -S all -B build -G Ninja -DCMAKE_BUILD_TYPE=CIFast
#   cmake --build build -j4 && ctest --test-dir build

project(BuildAllStability LANGUAGES CXX)

option(GTOPT_STABILITY_BUILD_STANDALONE "Build the gtopt_dyn binary" ON)
option(GTOPT_STABILITY_BUILD_ORACLE
       "Build the gtopt_oracle stability-oracle prototype" ON)
option(GTOPT_STABILITY_BUILD_TESTS "Build the doctest suite" ON)

enable_testing()
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/.. ${CMAKE_BINARY_DIR}/gtopt_stability)

if(GTOPT_STABILITY_BUILD_STANDALONE)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../standalone
                   ${CMAKE_BINARY_DIR}/standalone)
endif()
if(GTOPT_STABILITY_BUILD_ORACLE)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../oracle
                   ${CMAKE_BINARY_DIR}/oracle)
endif()
if(GTOPT_STABILITY_BUILD_TESTS)
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../test ${CMAKE_BINARY_DIR}/test)
endif()

# libFuzzer targets (clang only; configure with
# CMAKE_CXX_FLAGS="-fsanitize=fuzzer-no-link,address,undefined"); without
# them, GTOPT_STABILITY_FUZZ_REPLAY replays the committed corpora as
# plain ctests of the regular build (fuzz/CMakeLists.txt).
option(GTOPT_STABILITY_BUILD_FUZZERS "Build the libFuzzer targets" OFF)
option(GTOPT_STABILITY_FUZZ_REPLAY
       "Replay the fuzz corpora as regular tests (no libFuzzer)" ON)
if(GTOPT_STABILITY_BUILD_FUZZERS
   OR (GTOPT_STABILITY_FUZZ_REPLAY AND GTOPT_STABILITY_BUILD_TESTS))
  add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../fuzz ${CMAKE_BINARY_DIR}/fuzz)
endif()
