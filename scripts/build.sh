#!/usr/bin/env bash
# Build and validate a simulation configuration.
#
# Controllers and protocols come from the installed Plexe 3.2 and Veins 5.3.1
# libraries. The platoon maneuvers in src/grad are this repository's own C++
# and are compiled into a separate library; Plexe itself is not modified. Steps:
#   1. check the toolchain (scripts/environment_check.sh),
#   2. compile src/grad (scripts/build_library.sh),
#   3. load the Veins and Plexe libraries, the NED files and the scenario's
#      omnetpp.ini with opp_run, and check that the scenario configuration
#      expands to the expected number of runs.
# Any failure stops the script with a non-zero exit status.
#
# Usage:
#   scripts/build.sh --request <execution_request.json>
#   scripts/build.sh --ini-file <path> --config <name>
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

request_file=""
ini_file=""
config_name=""

while [ $# -gt 0 ]; do
    case "$1" in
        --request)    request_file="${2:?--request needs a value}"; shift 2 ;;
        --ini-file)   ini_file="${2:?--ini-file needs a value}"; shift 2 ;;
        --config)     config_name="${2:?--config needs a value}"; shift 2 ;;
        -h|--help)    sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) die "unknown argument '$1' (see --help)" ;;
    esac
done

if [ -n "$request_file" ]; then
    [ -f "$request_file" ] || die "request file not found: '$request_file'"
    while IFS='=' read -r key value; do
        case "$key" in
            ini_file)     ini_file="$value" ;;
            config_name)  config_name="$value" ;;
        esac
    done < <(python3 "$REPO_ROOT/scripts/lib/parse_request.py" "$request_file" "$REPO_ROOT")
fi

[ -n "$ini_file" ] || die "no ini file specified (use --request or --ini-file + --config)"
[ -n "$config_name" ] || die "no config name specified (use --request or --ini-file + --config)"
[ -f "$REPO_ROOT/$ini_file" ] || die "$ini_file not found"

sim_dir="$REPO_ROOT/$(dirname "$ini_file")"

log "step 1/3: toolchain check"
if ! "$REPO_ROOT/scripts/environment_check.sh"; then
    [ "${V2V_ALLOW_VERSION_MISMATCH:-0}" = "1" ] || die "toolchain check failed"
    log "warning: toolchain check failed; continuing because V2V_ALLOW_VERSION_MISMATCH=1"
fi
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment"

log "step 2/3: compiling src/grad"
"$REPO_ROOT/scripts/build_library.sh" >&2 || die "compiling src/grad failed"

log "step 3/3: validating $config_name ($ini_file)"
out="$(cd "$sim_dir" && opp_run_plexe -u Cmdenv -c "$config_name" -q numruns 2>&1)" \
    || { echo "$out" >&2; die "opp_run could not load config '$config_name' from $ini_file"; }
n="$(echo "$out" | sed -n 's/^Number of runs: \([0-9][0-9]*\)$/\1/p' | tail -n 1)"
[ "$n" = "1" ] || { echo "$out" >&2; die "$config_name: expected 1 run per repetition, got '${n:-none}'"; }
(cd "$sim_dir" && opp_run_plexe -u Cmdenv -c "$config_name" -q runs 2>&1 | grep -E '^Run [0-9]+:') >&2 \
    || die "$config_name: could not list runs"
log "$config_name: ok (libraries, NED and ini load; 1 run)"

log "build/validation succeeded"
