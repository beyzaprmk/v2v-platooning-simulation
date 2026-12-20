#!/usr/bin/env bash
# Build and run the C++ unit tests in tests/unit (standalone, no OMNeT++).
# Compiler: $CXX (default g++), C++17, the language level OMNeT++ 6.2 uses.
# Exit status: 0 if every test binary builds and passes, 1 otherwise.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
CXX="${CXX:-g++}"

status=0
for src in "$here"/test_*.cc; do
    name="$(basename "$src" .cc)"
    echo "== $name"
    "$CXX" -std=c++17 -Wall -Wextra -Werror -O2 -o "$out/$name" "$src" || { echo "BUILD FAILED: $name"; status=1; continue; }
    "$out/$name" || status=1
done
exit "$status"
