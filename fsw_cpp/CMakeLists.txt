# C++ flight software for SpacecraftNGC.
#
#   sh fsw_cpp/tools/build.sh [--test]              Linux or Raspberry Pi
#   wsl.exe -e sh fsw_cpp/tools/build.sh [--test]   Windows, inside WSL
#
# Targets:
#   ngc_fsw_lib     the flight software: estimators, control laws, guidance, modes, FDIR
#   ngc_fsw         a process that runs the library behind the message stream (stdin/stdout)
#   ngc_fsw_tests   GoogleTest unit tests
#   wire_roundtrip  the cross-language wire-format check (also built by tests/test_fsw_interface.py)
#
# CMake describes the build; Ninja (or make) runs it.  A target is a unit with its own
# sources, include paths and flags.  PUBLIC settings pass to anything that links the
# target; PRIVATE settings stay inside it.

cmake_minimum_required(VERSION 3.24)
project(ngc_fsw LANGUAGES CXX)

# ISO C++20 with no compiler extensions (-std=c++20, not -std=gnu++20), so code that
# builds here also builds with another compiler.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
# Optimized, with debug symbols, and with assert() left on.  The default RelWithDebInfo
# adds -DNDEBUG, which removes every assert, including Eigen's checks for size and
# aliasing errors.  Fixed-size checks cost almost nothing, so they stay.
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g")

include(FetchContent)

# Eigen: header-only linear algebra.  SOURCE_SUBDIR points at a folder with no
# CMakeLists.txt, so CMake only downloads Eigen and does not build its tests.
FetchContent_Declare(eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
    SOURCE_SUBDIR no-cmake)
FetchContent_MakeAvailable(eigen)
add_library(eigen INTERFACE)
# SYSTEM: warnings inside Eigen's headers are not reported, so -Werror applies only to our code.
target_include_directories(eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})

FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# Warnings that catch real bugs in numeric code:
#   -Wconversion -Wsign-conversion  silent double→int or int→size_t conversions
#   -Wshadow                        a local that hides a member or outer variable
#   -Wdouble-promotion              float silently widened to double
set(NGC_WARNINGS -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
                 -Wdouble-promotion -Wnon-virtual-dtor -Werror)

# Flight rules for the flight software itself:
#   -fno-exceptions  no exceptions: errors are return values (see fsw.hpp)
#   -fno-rtti        no dynamic_cast or typeid
#   -ffp-contract=off  no fused multiply-add.  An FMA rounds once where a*b+c rounds twice,
#                      so results would differ between x86 (no FMA by default) and the
#                      Raspberry Pi's ARM (FMA by default).  Off keeps them identical.
set(NGC_FLIGHT_FLAGS -fno-exceptions -fno-rtti -ffp-contract=off)

add_library(ngc_fsw_lib STATIC
    src/ephemeris.cpp
    src/geomagnetic.cpp
    src/attitude_determination.cpp
    src/mekf.cpp
    src/estimators.cpp
    src/control_laws.cpp
    src/pointing.cpp
    src/allocation.cpp
    src/guidance.cpp
    src/navigation.cpp
    src/commands.cpp
    src/fdir.cpp
    src/modes.cpp
    src/fsw.cpp)
target_include_directories(ngc_fsw_lib PUBLIC include)
target_link_libraries(ngc_fsw_lib PUBLIC eigen)
target_compile_options(ngc_fsw_lib PRIVATE ${NGC_WARNINGS} ${NGC_FLIGHT_FLAGS})

add_executable(ngc_fsw app/fsw_process.cpp)
target_link_libraries(ngc_fsw PRIVATE ngc_fsw_lib)
target_compile_options(ngc_fsw PRIVATE ${NGC_WARNINGS} ${NGC_FLIGHT_FLAGS})

add_executable(wire_roundtrip tests/wire_roundtrip.cpp)
target_include_directories(wire_roundtrip PRIVATE include)
target_compile_options(wire_roundtrip PRIVATE ${NGC_WARNINGS})

# Tests keep exceptions: GoogleTest reports failures with them.  They test the same
# library, built with the flight flags above.
enable_testing()
add_executable(ngc_fsw_tests
    tests/test_math.cpp
    tests/test_attitude_determination.cpp
    tests/test_geomagnetic.cpp
    tests/test_mekf.cpp
    tests/test_control_laws.cpp
    tests/test_modes.cpp
    tests/test_fsw.cpp
    tests/test_navigation.cpp)
target_link_libraries(ngc_fsw_tests PRIVATE ngc_fsw_lib GTest::gtest_main)
target_compile_options(ngc_fsw_tests PRIVATE ${NGC_WARNINGS})
include(GoogleTest)
gtest_discover_tests(ngc_fsw_tests)
