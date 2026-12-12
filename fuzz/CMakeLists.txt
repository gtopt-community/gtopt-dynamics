# Fuzz harnesses of gtopt-dynamics (docs/validacion-entradas.md), the
# pattern of gtopt's fuzz/.  Two builds of the same harness sources:
#
# - GTOPT_STABILITY_BUILD_FUZZERS=ON (clang, ASan + UBSan in
#   CMAKE_CXX_FLAGS): libFuzzer targets for the long, opt-in runs, and a
#   ctest that replays each committed corpus with -runs=0;
# - otherwise, GTOPT_STABILITY_FUZZ_REPLAY=ON (default, any compiler):
#   each harness linked to replay_main.cpp, a plain driver that runs it
#   once per committed corpus file (seeds and past crash inputs).  These
#   are ordinary fast ctests of the regular build, so a regression or a
#   harness that no longer compiles fails the suite.

# gtopt's C++ standard (C++26), as test/ and standalone/ do: without it
# the harnesses compiled as gnu++20 and failed in <expected>
list(APPEND CMAKE_MODULE_PATH "${GTOPT_STABILITY_GTOPT_DIR}/cmake_local")
include(CxxStandard)

set(GTOPT_STAB_FUZZ_TARGETS case_json dyn_build case_files op_point protection_library)

if(GTOPT_STABILITY_BUILD_FUZZERS)
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(WARNING "GTOPT_STABILITY_BUILD_FUZZERS needs clang (libFuzzer)")
    return()
  endif()
  get_target_property(_stab_real gtopt_stability::gtopt_stability ALIASED_TARGET)
  if(NOT _stab_real)
    set(_stab_real gtopt_stability::gtopt_stability)
  endif()
  # coverage guidance inside the library, not only the harness
  target_compile_options(${_stab_real} PRIVATE -fsanitize=fuzzer-no-link)
endif()

foreach(_t IN LISTS GTOPT_STAB_FUZZ_TARGETS)
  if(GTOPT_STABILITY_BUILD_FUZZERS)
    set(_exe fuzz_stab_${_t})
    add_executable(${_exe} "${CMAKE_CURRENT_LIST_DIR}/fuzz_${_t}.cpp")
    target_compile_options(${_exe} PRIVATE -fsanitize=fuzzer)
    target_link_options(${_exe} PRIVATE -fsanitize=fuzzer)
    set(_args -runs=0)
    set(_name fuzz.stab.${_t}.corpus)
  else()
    set(_exe fuzz_replay_${_t})
    add_executable(${_exe} "${CMAKE_CURRENT_LIST_DIR}/fuzz_${_t}.cpp"
                           "${CMAKE_CURRENT_LIST_DIR}/replay_main.cpp")
    set(_args)
    set(_name fuzz.stab.${_t}.replay)
  endif()
  target_link_libraries(${_exe} PRIVATE gtopt_stability::gtopt_stability)
  target_compile_definitions(${_exe}
    PRIVATE GTOPT_STAB_CASES_DIR="${CMAKE_CURRENT_LIST_DIR}/../cases")
  add_test(NAME ${_name}
           COMMAND ${_exe} ${_args} "${CMAKE_CURRENT_LIST_DIR}/corpus/${_t}")
  set_tests_properties(${_name} PROPERTIES LABELS fuzz TIMEOUT 300)
endforeach()
