#!/bin/sh
# Build tools for the C++ flight software, installed for this user only (no sudo):
# CMake and Ninja from PyPI into a private virtual environment.  GoogleTest is fetched
# by CMake itself at configure time.
#
#   wsl.exe -e sh fsw_cpp/tools/setup_wsl_tools.sh        (from the repo root, on Windows)
#
# Remove with:  rm -rf ~/.local/share/spacecraftngc/cpp-tools
# With root you could instead:  sudo apt-get install cmake ninja-build g++
set -eu
TOOLS="${HOME}/.local/share/spacecraftngc/cpp-tools"
if [ ! -x "${TOOLS}/bin/cmake" ]; then
    python3 -m venv "${TOOLS}"
    "${TOOLS}/bin/python" -m pip install --quiet --upgrade pip
    "${TOOLS}/bin/python" -m pip install --quiet "cmake>=3.24" ninja
fi
"${TOOLS}/bin/cmake" --version | head -n 1
"${TOOLS}/bin/ninja" --version
g++ --version | head -n 1
