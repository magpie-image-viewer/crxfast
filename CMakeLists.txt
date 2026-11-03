# SPDX-License-Identifier: LGPL-2.1-only
#
# crxfast: shared library libcrxfast (crxfast.dll on Windows) and the crxmeta tool.
#
#   cmake -B build                       # fetches imgcore only; no LibRaw
#   cmake --build build -j               # Linux / macOS
#   cmake --build build --config Release # Visual Studio generators
#
# Options:
#   CRXFAST_LIBRAW_REFERENCE  OFF by default. ON fetches LibRaw 0.22.1 (or uses LIBRAW_DIR, an existing LibRaw
#                   source tree, 0.21 or newer) and builds the reference tool crxbench, which compares crxfast with
#                   LibRaw's own decoder (also used by tools/parity.py, tools/window_all.py, tests/test_render.py).
#                   The library never contains LibRaw code, with or without this option.
#   CRXFAST_MARCH   GCC/Clang -march value; default "native" where the compiler accepts it, so the
#                   library is tuned for the machine that builds it. "generic" (or an empty value)
#                   gives a portable build for the compiler's default target; znver5, znver4,
#                   x86-64-v3 and so on select a specific CPU. With MSVC the value is passed as
#                   /arch: (AVX2, AVX512; x86-64-v3 and x86-64-v4 map to them), and nothing is passed by default.
#                   x86-64-v3 (AVX2, BMI2, FMA) runs on Intel Skylake and AMD Zen 1 and later. A library built
#                   for a newer ISA than the running CPU answers every call with the error CRXFAST_E_CPU
#                   instead of crashing (src/cpucheck.cpp).
#   CRXFAST_JPEG    export crxfast_encode_jpeg (threaded baseline JPEG encode with libjpeg-turbo); default ON when
#                   find_package(JPEG) finds a libjpeg (libjpeg-turbo recommended). Without it the export is absent
#                   and nothing else changes. Windows: vcpkg install libjpeg-turbo, -DCMAKE_TOOLCHAIN_FILE=<vcpkg>.
#   CRXFAST_TOOLS   build crxmeta, and crxbench with CRXFAST_LIBRAW_REFERENCE (default ON)
#   CRXFAST_BUILD_TESTS  build and register the test_prune and test_cpu_opt executables and the test_render script (default OFF)
cmake_minimum_required(VERSION 3.16)
project(crxfast VERSION 0.2.0 LANGUAGES C CXX)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

# imgcore: shared header-only support library, pulled with FetchContent (no submodule). Point a build at a
# local checkout with -DFETCHCONTENT_SOURCE_DIR_IMGCORE=<path>.
include(FetchContent)
set(IMGCORE_GIT_TAG "bec5728bcc1299c776de3eadaacd711f862ecc71" CACHE STRING "imgcore commit to build against")
FetchContent_Declare(imgcore
  GIT_REPOSITORY https://github.com/magpie-image-viewer/imgcore.git
  GIT_TAG ${IMGCORE_GIT_TAG})
FetchContent_MakeAvailable(imgcore)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

option(CRXFAST_TOOLS "Build the crxmeta tool (and crxbench with CRXFAST_LIBRAW_REFERENCE)" ON)
option(CRXFAST_BUILD_TESTS "Build and register the test_prune and test_cpu_opt tests" OFF)
option(CRXFAST_JPEG "Export crxfast_encode_jpeg (needs libjpeg)" ON)
option(CRXFAST_LIBRAW_REFERENCE "Fetch LibRaw and build the reference tool crxbench (not part of the library)" OFF)
set(LIBRAW_DIR "" CACHE PATH "LibRaw source tree to use instead of downloading a release (CRXFAST_LIBRAW_REFERENCE)")
set(CRXFAST_LIBRAW_VERSION "0.22.1" CACHE STRING "LibRaw release fetched when LIBRAW_DIR is not set")
set(CRXFAST_LIBRAW_SHA256 "e676248284075605aa2697a66eeed7dc258820bd1d4988c724d29edffd726726"
    CACHE STRING "SHA-256 of the LibRaw release tarball (empty to skip the check)")

# ---------------------------------------------------------------- LibRaw reference (optional, static, PIC, no threads)
if(CRXFAST_LIBRAW_REFERENCE)
  if(LIBRAW_DIR)
    get_filename_component(LIBRAW_SRC "${LIBRAW_DIR}" ABSOLUTE)
  else()
    set(_libraw_hash "")
    if(CRXFAST_LIBRAW_SHA256)
      set(_libraw_hash URL_HASH SHA256=${CRXFAST_LIBRAW_SHA256})
    endif()
    FetchContent_Declare(libraw
      URL https://github.com/LibRaw/LibRaw/archive/refs/tags/${CRXFAST_LIBRAW_VERSION}.tar.gz
      ${_libraw_hash}
      SOURCE_SUBDIR no-cmake-project)   # LibRaw has no CMake build; only the sources are needed
    FetchContent_MakeAvailable(libraw)
    set(LIBRAW_SRC "${libraw_SOURCE_DIR}")
  endif()
  if(NOT EXISTS "${LIBRAW_SRC}/libraw/libraw.h")
    message(FATAL_ERROR "no LibRaw source tree at '${LIBRAW_SRC}' (libraw/libraw.h is missing)")
  endif()

  # The object list of LibRaw's Makefile.dist: every source file except the *_ph.cpp fragments,
  # which are #included by other files.
  file(GLOB LIBRAW_SOURCES "${LIBRAW_SRC}/src/*.cpp" "${LIBRAW_SRC}/src/*/*.cpp")
  list(FILTER LIBRAW_SOURCES EXCLUDE REGEX "_ph\\.cpp$")
  add_library(crxfast_libraw STATIC ${LIBRAW_SOURCES})
  target_include_directories(crxfast_libraw PUBLIC "${LIBRAW_SRC}")
  # LIBRAW_NOTHREADS changes the layout of the LibRaw class, so it is PUBLIC: every user of the
  # LibRaw headers (crxbench) must see the same value.
  target_compile_definitions(crxfast_libraw PUBLIC LIBRAW_NOTHREADS)
  if(WIN32)
    target_compile_definitions(crxfast_libraw PUBLIC LIBRAW_NODLL WIN32 _CRT_SECURE_NO_WARNINGS)
    target_link_libraries(crxfast_libraw PUBLIC ws2_32)
  endif()
  if(MSVC)
    target_compile_options(crxfast_libraw PRIVATE /O2 /EHsc /W0 /fp:precise)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")  # clang-cl maps /fp:precise to -ffp-contract=on
      target_compile_options(crxfast_libraw PRIVATE /clang:-ffp-contract=off)
    endif()
  else()
    target_compile_options(crxfast_libraw PRIVATE -O2 -w -ffp-contract=off)
  endif()
  if(NOT WIN32)
    target_link_libraries(crxfast_libraw PUBLIC m)
  endif()
endif()

# ---------------------------------------------------------------- target instruction set
include(CheckCXXCompilerFlag)
if(NOT DEFINED CRXFAST_MARCH)
  set(_march_default "")
  if(NOT MSVC)
    check_cxx_compiler_flag("-march=native" CRXFAST_HAVE_MARCH_NATIVE)
    if(CRXFAST_HAVE_MARCH_NATIVE)
      set(_march_default "native")
    endif()
  endif()
  set(CRXFAST_MARCH "${_march_default}" CACHE STRING
      "-march value (native, generic, znver5, x86-64-v3, ...) or MSVC /arch value (AVX2, AVX512)")
endif()
set(CRXFAST_ARCH_FLAGS "")
if(CRXFAST_MARCH AND NOT CRXFAST_MARCH STREQUAL "generic")
  if(MSVC)
    # the GCC/Clang levels map to the nearest /arch value, so one -DCRXFAST_MARCH=x86-64-v3 builds everywhere
    set(_crx_msvc_arch "${CRXFAST_MARCH}")
    if(CRXFAST_MARCH STREQUAL "x86-64-v3")
      set(_crx_msvc_arch "AVX2")
    elseif(CRXFAST_MARCH STREQUAL "x86-64-v4")
      set(_crx_msvc_arch "AVX512")
    endif()
    set(CRXFAST_ARCH_FLAGS "/arch:${_crx_msvc_arch}")
  else()
    set(CRXFAST_ARCH_FLAGS "-march=${CRXFAST_MARCH}")
  endif()
endif()
message(STATUS "crxfast: target ISA flags: '${CRXFAST_ARCH_FLAGS}'")

find_package(Threads REQUIRED)
set(CRXFAST_JPEG_ACTIVE OFF)
if(CRXFAST_JPEG)
  find_package(JPEG)
  if(JPEG_FOUND)
    set(CRXFAST_JPEG_ACTIVE ON)
  else()
    message(STATUS "crxfast: libjpeg not found, crxfast_encode_jpeg is not built")
  endif()
endif()

# ---------------------------------------------------------------- libcrxfast
add_library(crxfast SHARED src/api.cpp src/bitstream.cpp src/cr3open.cpp src/afring.cpp src/ctmd.cpp src/header.cpp src/io.cpp src/linedec.cpp
                              src/meta.cpp src/meta_tables.cpp src/plane.cpp src/qstep.cpp src/render.cpp src/shrink.cpp src/viewpass.cpp src/wavelet.cpp
                              src/isa_probe.cpp src/cpucheck.cpp)
target_include_directories(crxfast PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_definitions(crxfast PRIVATE CRXFAST_BUILD_DLL)
imgcore_library_defaults(crxfast)
imgcore_strict_fp(crxfast)
target_link_libraries(crxfast PRIVATE Threads::Threads)
target_link_libraries(crxfast PUBLIC imgcore::imgcore)
if(CRXFAST_JPEG_ACTIVE)
  target_sources(crxfast PRIVATE src/jpeg.cpp)
  target_link_libraries(crxfast PRIVATE JPEG::JPEG)
  message(STATUS "crxfast: crxfast_encode_jpeg with ${JPEG_LIBRARIES}")
endif()
# The target ISA flags go to every source except cpucheck.cpp, the run-time CPU check, which has to run on a CPU
# that lacks the target ISA (isa_probe.cpp keeps the flags: it reports what the build was compiled for).
get_target_property(_crx_sources crxfast SOURCES)
list(REMOVE_ITEM _crx_sources "src/cpucheck.cpp")
if(CRXFAST_ARCH_FLAGS)
  set_source_files_properties(${_crx_sources} PROPERTIES COMPILE_OPTIONS "${CRXFAST_ARCH_FLAGS}")
endif()
# cr3open.cpp reproduces LibRaw's float arithmetic for the colour matrices: no FMA contraction there.
if(NOT MSVC)
  set_property(SOURCE src/cr3open.cpp APPEND PROPERTY COMPILE_OPTIONS "-ffp-contract=off")
endif()
if(MSVC)
  target_compile_options(crxfast PRIVATE /O2 /EHsc)
else()
  target_compile_options(crxfast PRIVATE -O3)
endif()
if(WIN32)
  set_target_properties(crxfast PROPERTIES PREFIX "" OUTPUT_NAME crxfast)
endif()

# ---------------------------------------------------------------- tools
if(CRXFAST_TOOLS)
  if(CRXFAST_LIBRAW_REFERENCE)
    add_executable(crxbench tools/crxbench.cpp)
    target_link_libraries(crxbench PRIVATE crxfast crxfast_libraw Threads::Threads)
    if(MSVC)
      target_compile_options(crxbench PRIVATE /O2 /EHsc)
    else()
      target_compile_options(crxbench PRIVATE -O2)
    endif()
  endif()
  add_executable(crxmeta tools/crxmeta.cpp)
  target_link_libraries(crxmeta PRIVATE crxfast)
  if(MSVC)
    target_compile_options(crxmeta PRIVATE /O2 /EHsc)
  else()
    target_compile_options(crxmeta PRIVATE -O2)
  endif()
endif()

# ---------------------------------------------------------------- tests
if(CRXFAST_BUILD_TESTS)
  enable_testing()
  add_executable(test_afring tests/test_afring.cpp src/afring.cpp)
  target_include_directories(test_afring PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_afring PRIVATE crxfast imgcore::imgcore Threads::Threads)
  add_test(NAME test_afring COMMAND test_afring)

  add_executable(test_prune tests/test_prune.cpp src/wavelet.cpp src/bitstream.cpp src/io.cpp src/linedec.cpp src/qstep.cpp)
  target_include_directories(test_prune PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_prune PRIVATE imgcore::imgcore Threads::Threads)
  if(MSVC)
    target_compile_options(test_prune PRIVATE /O2 /EHsc)
  else()
    target_compile_options(test_prune PRIVATE -O2)
  endif()
  add_test(NAME test_prune COMMAND test_prune)

  add_executable(test_cpu_opt tests/test_cpu_opt.cpp src/wavelet.cpp src/bitstream.cpp src/io.cpp src/linedec.cpp src/qstep.cpp)
  target_include_directories(test_cpu_opt PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_cpu_opt PRIVATE imgcore::imgcore Threads::Threads)
  if(MSVC)
    target_compile_options(test_cpu_opt PRIVATE /O2 /EHsc ${CRXFAST_ARCH_FLAGS})
  else()
    target_compile_options(test_cpu_opt PRIVATE -O2 ${CRXFAST_ARCH_FLAGS})
  endif()
  add_test(NAME test_cpu_opt COMMAND test_cpu_opt)

  add_executable(test_render_parity tests/test_render_parity.cpp src/render.cpp)
  target_include_directories(test_render_parity PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(test_render_parity PRIVATE imgcore::imgcore Threads::Threads)
  if(MSVC)
    target_compile_options(test_render_parity PRIVATE /O2 /EHsc ${CRXFAST_ARCH_FLAGS})
  else()
    target_compile_options(test_render_parity PRIVATE -O3 ${CRXFAST_ARCH_FLAGS})
  endif()
  add_test(NAME test_render_parity COMMAND test_render_parity)

  # numpy parity of crxfast_render; skips (passes) unless CRXFAST_TEST_CR3 lists CR3 files (see the script)
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME test_render COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_render.py")
    set_tests_properties(test_render PROPERTIES ENVIRONMENT "CRXFAST_LIB=$<TARGET_FILE:crxfast>"
                         SKIP_REGULAR_EXPRESSION "SKIP test_render")
    # the segmented JPEG encode against a single-pass libjpeg encode (PIL); skips without the export or PIL
    # the noise-model shrink of the finest wavelet level against a numpy reference fixture
    add_test(NAME test_shrink COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_shrink.py")
    set_tests_properties(test_shrink PROPERTIES ENVIRONMENT "CRXFAST_LIB=$<TARGET_FILE:crxfast>"
                         SKIP_REGULAR_EXPRESSION "SKIP test_shrink")
    # crxfast_viewpass against the numpy prototype's output (fixture tests/data/viewpass_fixture.npz)
    add_test(NAME test_viewpass COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_viewpass.py")
    set_tests_properties(test_viewpass PROPERTIES ENVIRONMENT "CRXFAST_LIB=$<TARGET_FILE:crxfast>"
                         SKIP_REGULAR_EXPRESSION "SKIP test_viewpass")
    # the run-time CPU check: passes here, and the forced failure (CRXFAST_TEST_CPU_FAIL) names the rebuild advice
    add_test(NAME test_cpu_check COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cpu_check.py")
    set_tests_properties(test_cpu_check PROPERTIES ENVIRONMENT "CRXFAST_LIB=$<TARGET_FILE:crxfast>")
    add_test(NAME test_jpeg COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_jpeg.py")
    set_tests_properties(test_jpeg PROPERTIES ENVIRONMENT "CRXFAST_LIB=$<TARGET_FILE:crxfast>"
                         SKIP_REGULAR_EXPRESSION "SKIP test_jpeg")
  endif()
endif()
