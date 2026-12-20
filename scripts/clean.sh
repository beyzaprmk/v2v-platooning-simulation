#!/usr/bin/env bash
# Remove files generated inside the repository.
#
# Usage:
#   scripts/clean.sh            remove OMNeT++ files that a manual run started
#                               in a scenario directory may leave behind
#                               (results/ and *.log there)
#   scripts/clean.sh --results  additionally delete <repo>/results/, the default
#                               output location of scripts/run.sh
#
# Output directories given with run.sh --output-dir outside the repository are
# never touched.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

remove_results=0
case "${1:-}" in
    "") ;;
    --results) remove_results=1 ;;
    *) die "unknown argument '$1' (usage: clean.sh [--results])" ;;
esac

for scn in $KNOWN_SCENARIOS; do
    d="$REPO_ROOT/$(scenario_dir "$scn")"
    [ -d "$d/results" ] && { log "removing $d/results"; rm -rf "$d/results"; }
    find "$d" -maxdepth 1 -name '*.log' -type f -print -delete
done

if [ "$remove_results" -eq 1 ] && [ -d "$REPO_ROOT/results" ]; then
    log "removing $REPO_ROOT/results"
    rm -rf "$REPO_ROOT/results"
fi
log "clean finished"
