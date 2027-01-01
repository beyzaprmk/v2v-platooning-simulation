#!/usr/bin/env bash
# Remove files generated inside the repository.
#
# Usage:
#   scripts/clean.sh            remove OMNeT++ files that a manual run started
#                               in a simulation directory may leave behind
#                               (results/ and *.log there), and the build
#                               products of src/grad
#   scripts/clean.sh --results  additionally delete <repo>/results/, the default
#                               output location of earlier scripts/run.sh runs
#
# Output directories given with run.sh --request (output_dir in the request)
# outside the repository are never touched.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

remove_results=0
case "${1:-}" in
    "") ;;
    --results) remove_results=1 ;;
    *) die "unknown argument '$1' (usage: clean.sh [--results])" ;;
esac

# Clean all simulation directories under omnetpp/simulations/
for d in "$REPO_ROOT"/omnetpp/simulations/*/; do
    [ -d "$d" ] || continue
    [ -d "$d/results" ] && { log "removing $d/results"; rm -rf "$d/results"; }
    find "$d" -maxdepth 1 -name '*.log' -type f -print -delete
done

# Build products of scripts/build_library.sh
rm -rf "$REPO_ROOT/out/grad"
rm -f "$REPO_ROOT"/src/grad/Makefile "$REPO_ROOT"/src/grad/libv2vgrad.* "$REPO_ROOT"/src/grad/messages/*_m.cc "$REPO_ROOT"/src/grad/messages/*_m.h

if [ "$remove_results" -eq 1 ] && [ -d "$REPO_ROOT/results" ]; then
    log "removing $REPO_ROOT/results"
    rm -rf "$REPO_ROOT/results"
fi
log "clean finished"
