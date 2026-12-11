#!/usr/bin/env bash
# Build the C++ bearing solver library (libbearing.so) and the CLI.
# Uses only the system C++ compiler; no network or CMake required.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
CPP="${ROOT}/cpp"
BUILD="${CPP}/build"
mkdir -p "${BUILD}"

CXX="${CXX:-g++}"
CXXFLAGS="${CXXFLAGS:--std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter -fPIC}"

echo "[build] compiler: $(${CXX} --version | head -1)"
echo "[build] sources -> ${BUILD}"

# Shared library (the delivered solver library with the C/JSON ABI).
${CXX} ${CXXFLAGS} -shared \
    -I"${CPP}/include" \
    "${CPP}/src/bearing_api.cpp" \
    "${CPP}/src/bearing_core.cpp" \
    -o "${BUILD}/libbearing.so"

# CLI linked directly against the same translation units (no rpath hassle).
${CXX} ${CXXFLAGS} \
    -I"${CPP}/include" \
    "${CPP}/src/cli.cpp" \
    "${CPP}/src/bearing_api.cpp" \
    "${CPP}/src/bearing_core.cpp" \
    -o "${BUILD}/bearing_cli"

# Optional static archive for embedders.
${CXX} ${CXXFLAGS} -c -I"${CPP}/include" "${CPP}/src/bearing_core.cpp" -o "${BUILD}/bearing_core.o"
${CXX} ${CXXFLAGS} -c -I"${CPP}/include" "${CPP}/src/bearing_api.cpp" -o "${BUILD}/bearing_api.o"
ar rcs "${BUILD}/libbearing_static.a" "${BUILD}/bearing_core.o" "${BUILD}/bearing_api.o"

echo "[build] OK:"
ls -lh "${BUILD}/libbearing.so" "${BUILD}/bearing_cli" "${BUILD}/libbearing_static.a"
"${BUILD}/bearing_cli" --version
