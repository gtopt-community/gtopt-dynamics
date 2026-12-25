cmake_minimum_required(VERSION 3.31.6)

# gtopt-dynamics core library: AC initialisation, DAE assembly and the
# time-domain integrators of the RMS (phasor) simulator.  Mirrors gtopt's
# layout: library at the root, standalone/ binary, test/ doctest suite,
# all/ super-project.
#
# gtopt (its sparse LU, AC power flow, basic types, daw_json_link and its
# CMake modules) is consumed as a library, never copied.  The commit is
# pinned in gtopt.lock:
#   1. -DGTOPT_SOURCE_DIR=<checkout>: that checkout (a warning, or an
#      error with GTOPT_STABILITY_STRICT_LOCK, when its HEAD is not the
#      locked commit);
#   2. otherwise the locked commit, fetched from the lock's url (override
#      with -DGTOPT_GIT_URL=..., e.g. file:///<local clone>).
# There is no default checkout path.

project(
  gtopt_stability
  VERSION 1.1.0
  LANGUAGES CXX
)

# Self-contained installs: never ~/.local or /usr/local.
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
  set(CMAKE_INSTALL_PREFIX "$ENV{HOME}/opt/gtopt" CACHE PATH
      "install prefix (bin/, lib/, share/)" FORCE)
endif()

if(PROJECT_SOURCE_DIR STREQUAL PROJECT_BINARY_DIR)
  message(FATAL_ERROR "In-source builds not allowed.")
endif()

# ---- gtopt (gtopt.lock) ------------------------------------------------------
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/gtopt.lock" _lock_lines
     REGEX "^[a-z_]+ ")
foreach(_l IN LISTS _lock_lines)
  if(_l MATCHES "^sha ([0-9a-f]+)$")
    set(GTOPT_LOCK_SHA "${CMAKE_MATCH_1}")
  elseif(_l MATCHES "^url (.+)$")
    set(_gtopt_lock_url "${CMAKE_MATCH_1}")
  endif()
endforeach()
string(LENGTH "${GTOPT_LOCK_SHA}" _gtopt_lock_len)
# (CMake regexes have no {n} quantifier: the length is checked apart)
if(NOT GTOPT_LOCK_SHA MATCHES "^[0-9a-f]+$" OR NOT _gtopt_lock_len EQUAL 40
   OR NOT _gtopt_lock_url)
  message(FATAL_ERROR "gtopt.lock: needs 'sha <40 hex>' and 'url <git url>'")
endif()
set(GTOPT_SOURCE_DIR "" CACHE PATH
    "gtopt checkout to build against (empty: fetch the gtopt.lock commit)")
set(GTOPT_GIT_URL "${_gtopt_lock_url}" CACHE STRING
    "where the gtopt.lock commit is fetched from")
option(GTOPT_STABILITY_STRICT_LOCK
       "A GTOPT_SOURCE_DIR whose HEAD is not the gtopt.lock commit is an error"
       OFF)

if(GTOPT_SOURCE_DIR)
  if(NOT EXISTS "${GTOPT_SOURCE_DIR}/include/gtopt/sparse_lu.hpp")
    message(FATAL_ERROR "GTOPT_SOURCE_DIR=${GTOPT_SOURCE_DIR} is not a gtopt checkout")
  endif()
  find_package(Git QUIET)
  set(_gtopt_head "")
  if(GIT_FOUND)
    execute_process(
      COMMAND "${GIT_EXECUTABLE}" -C "${GTOPT_SOURCE_DIR}" rev-parse HEAD
      OUTPUT_VARIABLE _gtopt_head OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET)
  endif()
  if(NOT _gtopt_head STREQUAL GTOPT_LOCK_SHA)
    set(_msg "gtopt checkout ${GTOPT_SOURCE_DIR} is at '${_gtopt_head}', "
             "gtopt.lock pins ${GTOPT_LOCK_SHA}")
    if(GTOPT_STABILITY_STRICT_LOCK)
      message(FATAL_ERROR ${_msg})
    endif()
    message(WARNING ${_msg})
  endif()
  set(_gtopt_src "${GTOPT_SOURCE_DIR}")
else()
  include(FetchContent)
  # populate only (SOURCE_SUBDIR without a CMakeLists): gtopt itself is
  # added below with CPM, after its modules are on the path
  FetchContent_Declare(gtopt_src
    GIT_REPOSITORY "${GTOPT_GIT_URL}"
    GIT_TAG "${GTOPT_LOCK_SHA}"
    SOURCE_SUBDIR "_populate_only_")
  FetchContent_MakeAvailable(gtopt_src)
  set(_gtopt_src "${gtopt_src_SOURCE_DIR}")
endif()
message(STATUS "gtopt-dynamics: gtopt from ${_gtopt_src} (lock ${GTOPT_LOCK_SHA})")
# the subprojects (test/, standalone/) read the modules from here
set(GTOPT_STABILITY_GTOPT_DIR "${_gtopt_src}" CACHE INTERNAL "")
# gtopt_dyn --version (standalone/)
set(GTOPT_STABILITY_VERSION "${PROJECT_VERSION}" CACHE INTERNAL "")

# gtopt's CMake modules (never copies)
list(APPEND CMAKE_MODULE_PATH "${_gtopt_src}/cmake_local" "${_gtopt_src}/cmake")
include(CxxStandard)
include(BuildTypeDefault)
# MinGW (Windows): the big C++26 TUs exceed the 2^15 sections of a plain
# COFF object ("file too big"); bigobj lifts it, as in gtopt's own
# CMakeLists.txt (its add_compile_options does not reach these targets).
if(MINGW)
  add_compile_options(-Wa,-mbig-obj)
endif()
include(FastLinker)
include(CompilerCheck)
include(CompilerWarnings)

set(CPM_SOURCE_CACHE "$ENV{HOME}/.cache/cpm" CACHE PATH "")
include("${_gtopt_src}/cmake/CPM.cmake")
include(Ccache)

# Optional pivoting sparse LU backends of gtopt: Eigen SparseLU (MPL-2.0,
# compiled in) and the KLU plugin (LGPL, dlopen'd, never linked into this
# library).  OFF by default: gtopt's builtin LU is the reference and takes
# every system of the integrators; these backends are only for an explicit
# `--lu klu|eigen` (comparisons), never a fallback.  gtopt is always built
# from source here (the gtopt.lock commit).
option(GTOPT_STABILITY_PIVOTING_LU
       "Build gtopt's Eigen backend and KLU plugin for explicit --lu" OFF)
if(GTOPT_STABILITY_PIVOTING_LU)
  find_path(_stab_eigen Eigen/SparseLU PATH_SUFFIXES eigen3)
  if(_stab_eigen)
    set(GTOPT_SPARSE_LU_EIGEN ON CACHE BOOL "")
  endif()
  find_path(_stab_klu klu.h PATH_SUFFIXES suitesparse)
  if(_stab_klu)
    set(GTOPT_SPARSE_LU_KLU ON CACHE BOOL "")
  endif()
endif()

# gtopt itself: built from the gtopt.lock source (default), or an
# installed gtopt (built with GTOPT_INSTALL_LIBRARY and
# GTOPT_INSTALL_HEADERS ON; -Dgtopt_DIR=<prefix>/lib/cmake/gtopt-<v>);
# its CMake modules above still come from the lock's source.
option(GTOPT_STABILITY_FIND_GTOPT
       "Link an installed gtopt (find_package) instead of the lock's source"
       OFF)
if(NOT TARGET gtopt::gtopt)
  if(GTOPT_STABILITY_FIND_GTOPT)
    # gtoptConfig.cmake links strong_type::strong_type and
    # daw::daw-json-link, header-only packages gtopt fetches with CPM but
    # does not install: supply them at gtopt's pins and with its daw
    # definitions (libgtopt.a was compiled with them) first.  CPM's module
    # file then satisfies find_dependency(strong_type).  TODO: drop once
    # gtopt's install ships them (reported to libgtopt_core).
    CPMAddPackage(
      NAME strong_type
      GITHUB_REPOSITORY rollbear/strong_type
      VERSION 15
      GIT_TAG 8a2b339474904887cbb9820c48cbe28d8d9af538 # v15, as gtopt
      SYSTEM YES
      EXCLUDE_FROM_ALL YES
    )
    if(NOT TARGET daw::daw-json-link)
      CPMAddPackage(
        NAME daw
        GITHUB_REPOSITORY beached/daw_json_link
        VERSION 3.31.0
        GIT_TAG 507bdd08853b1ebbcc3ea90a4a871cfcd163a80a # v3.31.0, as gtopt
        DOWNLOAD_ONLY YES
      )
      CPMAddPackage(
        NAME daw_header_libraries
        GITHUB_REPOSITORY beached/header_libraries
        GIT_TAG 57cb8d16a9ec60f0b119482859196a92213d3273 # v2.136.0
        DOWNLOAD_ONLY YES
      )
      CPMAddPackage(
        NAME daw_utf_range
        GITHUB_REPOSITORY beached/utf_range
        GIT_TAG b0b9cd05ea00f73d51cda5e3a2fd8fb004f5881d # v2.2.6
        DOWNLOAD_ONLY YES
      )
      add_library(daw::daw-json-link INTERFACE IMPORTED)
      target_include_directories(
        daw::daw-json-link SYSTEM
        INTERFACE "${daw_SOURCE_DIR}/include"
                  "${daw_header_libraries_SOURCE_DIR}/include"
                  "${daw_utf_range_SOURCE_DIR}/include"
      )
      target_compile_definitions(
        daw::daw-json-link INTERFACE DAW_USE_EXCEPTIONS=true DAW_NO_FLATTEN
                                     DAW_NO_FORCED_INLINE DAW_JSON_NO_SSE42
      )
    endif()
    # find_dependency(daw QUIET) still fails a REQUIRED find_package(gtopt)
    # (DOWNLOAD_ONLY writes no CPM module file): an empty config for the
    # target defined above
    if(NOT daw_DIR)
      set(_stab_daw_cfg "${CMAKE_CURRENT_BINARY_DIR}/daw_config")
      file(WRITE "${_stab_daw_cfg}/dawConfig.cmake"
           "# daw::daw-json-link is defined by gtopt-dynamics\n")
      set(daw_DIR "${_stab_daw_cfg}" CACHE PATH "" FORCE)
    endif()
    find_package(gtopt CONFIG REQUIRED)
  else()
    CPMAddPackage(NAME gtopt SOURCE_DIR "${_gtopt_src}")
  endif()
endif()
if(NOT TARGET gtopt::gtopt_core)
  message(FATAL_ERROR "gtopt without gtopt::gtopt_core: gtopt.lock needs "
                      "a gtopt with libgtopt_core (1.5.0)")
endif()

# ---- Library ----------------------------------------------------------------
file(GLOB_RECURSE headers CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/include/gtopt_stability/*.hpp")
file(GLOB_RECURSE sources CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/source/*.cpp")

add_library(${PROJECT_NAME} ${headers} ${sources})
add_library(gtopt_stability::gtopt_stability ALIAS ${PROJECT_NAME})
# linked into the oracle plugin (a MODULE), as gtopt's libraries are
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_set_warnings(${PROJECT_NAME})
# the compile-time check of the block graphs (static_assert(graph_ok(g)),
# block_graph.hpp) of the largest models (REEC_D: 83 fields, 48 VDL
# table points) needs more than clang's default 1M constexpr steps
target_compile_options(
  ${PROJECT_NAME}
  PRIVATE $<$<CXX_COMPILER_ID:Clang>:-fconstexpr-steps=4194304>
)
# where the bundled model library lives by default (model_library.cpp);
# GTOPT_STAB_LIBRARY wins at runtime.  An installer passes its own copy:
# -DGTOPT_DYN_LIBRARY_DIR=<prefix>/share/gtopt-dynamics/models
set(GTOPT_DYN_LIBRARY_DIR "${CMAKE_CURRENT_LIST_DIR}/library/models"
    CACHE PATH "Directory of the bundled model library read at runtime")
target_compile_definitions(
  ${PROJECT_NAME}
  PRIVATE GTOPT_DYN_LIBRARY_DIR="${GTOPT_DYN_LIBRARY_DIR}")
target_include_directories(
  ${PROJECT_NAME}
  PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>
)
# gtopt_core: merge_by_uid, PluginLoader, ResourcePool (the shared
# infrastructure); gtopt: the planning objects of --gtopt-case, the AC
# power flow, the sparse LU
target_link_libraries(${PROJECT_NAME} PUBLIC gtopt::gtopt_core gtopt::gtopt)

# LAPACK (BSD; liblapack-dev, a declared gtopt dependency): the dense
# eigen-solves of the small-signal analysis (dgeevx, zgees, ztrsen,
# ztrevc; source/lapack_dense.cpp).  Without it the library still builds
# and `--small-signal` reports that LAPACK is missing.
option(GTOPT_STABILITY_LAPACK "Link LAPACK for the small-signal analysis" ON)
if(GTOPT_STABILITY_LAPACK)
  find_package(LAPACK)
  if(LAPACK_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE LAPACK::LAPACK)
    target_compile_definitions(${PROJECT_NAME} PRIVATE GTOPT_STAB_HAVE_LAPACK)
  else()
    message(WARNING "LAPACK not found: the small-signal analysis is disabled")
  endif()
endif()

# ---- Oracle plugin ------------------------------------------------------------
# libgtopt_oracle_stability.so: the C table of gtopt's oracle_plugin.h
# (docs/stability-env.md §6), loaded by gtopt with load_oracle_plugin
# (PluginLoader<StabilityOracleKind>, closed by default).  Like gtopt's
# own plugins: in <build>/plugins, the shared gtopt_plugin_build_tag
# entry point, an ELF build-id and its <plugin>.so.build-id manifest,
# installed to lib/gtopt/plugins.  Only the two entry points are exported
# (hidden visibility, the static libraries' symbols excluded).
option(GTOPT_STABILITY_BUILD_ORACLE_PLUGIN
       "Build libgtopt_oracle_stability.so" ON)
if(GTOPT_STABILITY_BUILD_ORACLE_PLUGIN AND NOT APPLE AND NOT WIN32)
  set(_stab_plugin gtopt_oracle_stability)
  add_library(${_stab_plugin} MODULE
              "${CMAKE_CURRENT_SOURCE_DIR}/plugin/oracle_entry.cpp"
              "${_gtopt_src}/plugins/common/plugin_build_tag.cpp")
  target_set_warnings(${_stab_plugin})
  if(TARGET gtopt_git_revision)
    add_dependencies(${_stab_plugin} gtopt_git_revision)
    target_include_directories(${_stab_plugin}
                               PRIVATE "${gtopt_BINARY_DIR}/generated")
  endif()
  target_link_libraries(${_stab_plugin} PRIVATE ${PROJECT_NAME})
  target_link_options(${_stab_plugin} PRIVATE "LINKER:--build-id=sha1"
                      "LINKER:--exclude-libs,ALL")
  set_target_properties(${_stab_plugin} PROPERTIES
    PREFIX "lib"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins"
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)
  if(CMAKE_READELF)
    add_custom_command(TARGET ${_stab_plugin} POST_BUILD
      COMMAND ${CMAKE_COMMAND} "-DREADELF=${CMAKE_READELF}"
              "-DFILE=$<TARGET_FILE:${_stab_plugin}>"
              -P "${_gtopt_src}/cmake_local/PluginBuildIdManifest.cmake"
      COMMENT "Writing build-id manifest for ${_stab_plugin}"
      VERBATIM)
    install(FILES "$<TARGET_FILE:${_stab_plugin}>.build-id"
            DESTINATION lib/gtopt/plugins)
  endif()
  install(TARGETS ${_stab_plugin} LIBRARY DESTINATION lib/gtopt/plugins)
endif()
