#!/usr/bin/env bash
# Build and validate the simulation.
#
# This milestone uses the controllers, protocols and applications compiled
# into the installed Plexe 3.2 and Veins 5.3.1 libraries; the repository has no
# C++ code of its own in the build yet (the files under src/ are empty
# placeholders and are not compiled). "Build" therefore means:
#   1. check the toolchain (scripts/environment_check.sh),
#   2. load the Veins and Plexe libraries, the NED files and the scenario's
#      omnetpp.ini with opp_run, and check that the scenario configuration
#      expands to the expected number of runs.
# Any failure stops the script with a non-zero exit status.
#
# Usage: scripts/build.sh [SCENARIO_ID]     (default: all known scenarios)
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

scenarios="${1:-$KNOWN_SCENARIOS}"

log "step 1/2: toolchain check"
if ! "$REPO_ROOT/scripts/environment_check.sh"; then
    [ "${V2V_ALLOW_VERSION_MISMATCH:-0}" = "1" ] || die "toolchain check failed"
    log "warning: toolchain check failed; continuing because V2V_ALLOW_VERSION_MISMATCH=1"
fi
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment"

for scn in $scenarios; do
    scn_dir="$(scenario_dir "$scn")" || die "unknown scenario '$scn' (known: $KNOWN_SCENARIOS)"
    cfg="$(scenario_config "$scn")"
    log "step 2/2: validating $scn ($scn_dir, config $cfg)"
    [ -f "$REPO_ROOT/$scn_dir/omnetpp.ini" ] || die "$scn_dir/omnetpp.ini not found"

    # -q numruns loads libraries, NED types and the ini file; errors in any of
    # them make opp_run exit non-zero.
    out="$(cd "$REPO_ROOT/$scn_dir" && opp_run_plexe -u Cmdenv -c "$cfg" -q numruns 2>&1)" \
        || { echo "$out" >&2; die "opp_run could not load $scn"; }
    n="$(echo "$out" | sed -n 's/^Number of runs: \([0-9][0-9]*\)$/\1/p' | tail -n 1)"
    [ "$n" = "1" ] || { echo "$out" >&2; die "$scn: expected 1 run per repetition, got '${n:-none}'"; }
    # Show the iteration variables of the selected run.
    (cd "$REPO_ROOT/$scn_dir" && opp_run_plexe -u Cmdenv -c "$cfg" -q runs 2>&1 | grep -E '^Run [0-9]+:') >&2 \
        || die "$scn: could not list runs"
    log "$scn: ok (libraries, NED and ini load; 1 run)"
done

log "build/validation succeeded"
