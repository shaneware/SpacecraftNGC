#!/bin/sh
# Configure, build and optionally test the C++ flight software.
#
#   sh fsw_cpp/tools/build.sh [--test]                 Linux or Raspberry Pi
#   wsl.exe -e sh fsw_cpp/tools/build.sh [--test]      Windows, inside WSL
#   python -m spacecraft_ngc.fsw.cpp build [--test]    the same, from Python
#
# The build directory is outside the repository, in the Linux file system
# ($NGC_FSW_BUILD, default ~/.cache/spacecraftngc/fsw_cpp-build): compiling across the
# Windows drive mount is several times slower.  The first configure downloads Eigen and
# GoogleTest; later builds recompile only what changed.
set -eu
SRC=$(cd "$(dirname "$0")/.." && pwd)
BUILD="${NGC_FSW_BUILD:-$HOME/.cache/spacecraftngc/fsw_cpp-build}"
TOOLS="$HOME/.local/share/spacecraftngc/cpp-tools/bin"
if command -v cmake >/dev/null 2>&1 && command -v ninja >/dev/null 2>&1; then
    CMAKE=cmake; CTEST=ctest
else
    [ -x "$TOOLS/cmake" ] || sh "$SRC/tools/setup_wsl_tools.sh" >&2
    PATH="$TOOLS:$PATH"; export PATH
    CMAKE="$TOOLS/cmake"; CTEST="$TOOLS/ctest"
fi
if [ ! -f "$BUILD/build.ninja" ]; then
    "$CMAKE" -S "$SRC" -B "$BUILD" -G Ninja >&2
fi
"$CMAKE" --build "$BUILD" >&2
if [ "${1:-}" = "--test" ]; then
    "$CTEST" --test-dir "$BUILD" --output-on-failure >&2
fi
echo "$BUILD/ngc_fsw"
