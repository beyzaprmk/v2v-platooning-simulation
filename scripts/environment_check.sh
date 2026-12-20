#!/usr/bin/env bash
# Read-only check of the simulation toolchain.
#
# Reports whether SUMO, OMNeT++, Veins and Plexe are present, whether their
# versions match the versions this repository was verified with, and whether
# the Veins and Plexe shared libraries are built. It changes nothing and
# installs nothing.
#
# Usage: scripts/environment_check.sh
# Exit status: 0 if every check passed, 1 otherwise.
set -uo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

failed=0
ok()   { printf '  [ok]    %-12s %s\n' "$1" "$2"; }
fail() { printf '  [FAIL]  %-12s %s\n' "$1" "$2"; failed=1; }

check_version() { # name actual expected
    if [ -z "$2" ]; then
        fail "$1" "not found"
    elif [ "$2" = "$3" ]; then
        ok "$1" "$2"
    else
        fail "$1" "found $2, expected $3"
    fi
}

check_lib() { # name path-without-extension
    if [ -f "$2.so" ] || [ -f "$2.dylib" ]; then
        ok "$1" "$(ls "$2".so "$2".dylib 2>/dev/null | head -n 1)"
    else
        fail "$1" "$2.so not found (library not built)"
    fi
}

echo "Toolchain check ($(uname -sm))"
setup_toolchain_env || true

check_version sumo     "$(sumo_version)"    "$EXPECTED_SUMO_VERSION"
check_version omnetpp  "$(omnetpp_version)" "$EXPECTED_OMNETPP_VERSION"
check_version veins    "$(veins_version)"   "$EXPECTED_VEINS_VERSION"
check_version plexe    "$(plexe_version)"   "$EXPECTED_PLEXE_VERSION"
check_lib     libveins "$VEINS_HOME/src/libveins"
check_lib     libplexe "$PLEXE_HOME/src/libplexe"
command -v python3 >/dev/null 2>&1 && ok python3 "$(python3 --version 2>&1)" || fail python3 "not found (needed for run manifests)"

if [ "$failed" -ne 0 ]; then
    echo "Result: FAILED"
    exit 1
fi
echo "Result: all checks passed"
exit 0
