#!/usr/bin/env bash
# Compile this repository's C++ modules (src/grad) into src/grad/libv2vgrad,
# linked against the installed Veins and Plexe. Neither of them is modified.
# Generated files are Git-ignored.
#
# Usage: scripts/build_library.sh
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment (run scripts/environment_check.sh)"

cd "$REPO_ROOT/src/grad"
opp_makemake -f --deep --make-so -o v2vgrad -O "$REPO_ROOT/out/grad" \
    -I. -I"$VEINS_HOME/src" -I"$PLEXE_HOME/src" \
    -L"$VEINS_HOME/src" -L"$PLEXE_HOME/src" -lveins -lplexe
make MODE=release -j"$(getconf _NPROCESSORS_ONLN)"
grad_lib_built || die "make succeeded but libv2vgrad was not created"
log "built $GRAD_LIB"
