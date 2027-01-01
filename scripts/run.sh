#!/usr/bin/env bash
# Run one simulation from an MSC-IC-001 execution request.
#
# OMNeT++ (Cmdenv) runs the scenario; Veins' TraCIScenarioManagerForker
# (via Plexe's PlexeScenarioManagerForker) starts SUMO and connects over TraCI.
#
# Usage:
#   scripts/run.sh --request <execution_request.json>
#
#   The execution request is a JSON file conforming to the MSC-IC-001 contract
#   (see interfaces/msc-ic-001.execution-request.schema.json).  It provides
#   the run_id, scenario_id, seed, simulation configuration (ini file, config
#   name, parameter overrides), output directory, and evidence requirements.
#
# Outputs in the assigned output directory:
#   *.vec, *.sca        OMNeT++ result files written by Plexe/Veins modules
#   omnetpp.log         Cmdenv standard output and error
#   sumo.log            SUMO message log; sumo-error.log: SUMO errors/warnings
#   run_manifest.json   MSC-IC-001 simulation manifest (provenance, artifacts)
#   telemetry_*.csv     Structured measurement telemetry (if requested)
#
# Exit status: the opp_run exit status if it failed; 3 if opp_run succeeded
# but no result files were written; 1 for usage or environment errors; 0 only
# if the simulation finished and result files exist.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

request_file=""

while [ $# -gt 0 ]; do
    case "$1" in
        --request)  request_file="${2:?--request needs a value}"; shift 2 ;;
        -h|--help)  sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) die "unknown argument '$1' (usage: run.sh --request <file>)" ;;
    esac
done

[ -n "$request_file" ] || die "missing --request <execution_request.json>"
[ -f "$request_file" ] || die "request file not found: '$request_file'"

# --- Parse and validate the execution request ---
run_id=""
scenario_id=""
seed=""
execution_mode=""
ini_file=""
config_name=""
out_dir=""
contract_version=""
opp_params=()
required_artifacts=()
required_telemetry=()
optional_telemetry=()

while IFS='=' read -r key value; do
    case "$key" in
        run_id)             run_id="$value" ;;
        scenario_id)        scenario_id="$value" ;;
        seed)               seed="$value" ;;
        execution_mode)     execution_mode="$value" ;;
        ini_file)           ini_file="$value" ;;
        config_name)        config_name="$value" ;;
        output_dir)         out_dir="$value" ;;
        contract_version)   contract_version="$value" ;;
        param:*)            opp_params+=("--${key#param:}=$value") ;;
        evidence_required_artifact:*)   required_artifacts+=("${value}") ;;
        evidence_required_telemetry:*)  required_telemetry+=("${value}") ;;
        evidence_optional_telemetry:*)  optional_telemetry+=("${value}") ;;
    esac
done < <(python3 "$REPO_ROOT/scripts/lib/parse_request.py" "$request_file" "$REPO_ROOT")

[ -n "$run_id" ] || die "request parsing failed: no run_id"
[ -n "$ini_file" ] || die "request parsing failed: no ini_file"
[ -n "$config_name" ] || die "request parsing failed: no config_name"
[ -n "$out_dir" ] || die "request parsing failed: no output_dir"

# --- Resolve simulation directory (directory containing the INI file) ---
sim_dir="$REPO_ROOT/$(dirname "$ini_file")"
[ -f "$REPO_ROOT/$ini_file" ] || die "$ini_file not found"

# --- Output directory isolation ---
if [ -e "$out_dir" ] && [ -n "$(ls -A "$out_dir" 2>/dev/null)" ]; then
    die "output directory '$out_dir' exists and is not empty"
fi
mkdir -p "$out_dir"
out_dir="$(cd "$out_dir" && pwd)"
[[ "$out_dir" != *" "* ]] || die "output directory path must not contain spaces: '$out_dir'"

# --- Toolchain setup ---
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment (run scripts/environment_check.sh)"
command -v sumo >/dev/null 2>&1 || die "sumo not found"
command -v opp_run >/dev/null 2>&1 || die "opp_run not found"

# --- Scenarios that use this repository's C++ modules need the library ---
if [ "$(basename "$sim_dir")" = "platoon_maneuvers" ] && ! grad_lib_built; then
    die "project library not built; run scripts/build.sh --request '$request_file' first"
fi

# --- Validate config section exists ---
validate_out="$(cd "$sim_dir" && opp_run_plexe -u Cmdenv -c "$config_name" -q numruns 2>&1)" \
    || { echo "$validate_out" >&2; die "opp_run could not load config '$config_name' from $ini_file"; }
numruns="$(echo "$validate_out" | sed -n 's/^Number of runs: \([0-9][0-9]*\)$/\1/p' | tail -n 1)"
[ -n "$numruns" ] || { echo "$validate_out" >&2; die "could not determine number of runs for '$config_name'"; }

started_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

# --- Build opp_run arguments ---
# Select exactly one run: the requested repetition (seed) of the config.
# --repeat makes repetition N exist; -r selects it.
opp_args=(
    -u Cmdenv
    -c "$config_name"
    --repeat=$((seed + 1))
    -r "\$repetition==$seed"
    --result-dir="$out_dir"
    "--*.manager.command=\"sumo --log $out_dir/sumo.log --error-log $out_dir/sumo-error.log\""
)

# Apply parameter overrides from the request (safe: each is a separate array element)
opp_args+=("${opp_params[@]+"${opp_params[@]}"}")

log "run_id $run_id, scenario $scenario_id (config $config_name), seed $seed"
log "output: $out_dir"

# --- Execute simulation ---
set +e
(cd "$sim_dir" && opp_run_plexe "${opp_args[@]}") > "$out_dir/omnetpp.log" 2>&1
opp_status=$?
set -e
finished_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

status=$opp_status
if [ "$opp_status" -eq 0 ] && ! ls "$out_dir"/*.sca >/dev/null 2>&1; then
    log "error: opp_run exited 0 but wrote no .sca file"
    status=3
fi

# --- Extract structured telemetry (if requested) ---
all_telemetry=()
[ "${#required_telemetry[@]}" -gt 0 ] && all_telemetry+=("${required_telemetry[@]}")
[ "${#optional_telemetry[@]}" -gt 0 ] && all_telemetry+=("${optional_telemetry[@]}")
if [ "${#all_telemetry[@]}" -gt 0 ] && [ "$opp_status" -eq 0 ]; then
    python3 "$REPO_ROOT/scripts/lib/extract_telemetry.py" \
        "$out_dir" "$run_id" "$scenario_id" "${all_telemetry[@]}" || \
        log "warning: telemetry extraction failed"
fi

# --- Generate MSC-IC-001 simulation manifest ---
# Build the full command for provenance recording
own_lib=()
if grad_lib_built; then own_lib=("-l" "$GRAD_LIB"); fi
full_command=("opp_run" "-l" "$VEINS_LIB" "-l" "$PLEXE_LIB" "${own_lib[@]+"${own_lib[@]}"}" "-n" "$(ned_path)" "${opp_args[@]}")

MANIFEST_STARTED_AT="$started_utc" \
MANIFEST_COMPLETED_AT="$finished_utc" \
MANIFEST_EXIT_STATUS="$status" \
MANIFEST_OPP_EXIT_STATUS="$opp_status" \
python3 "$REPO_ROOT/scripts/lib/generate_manifest.py" \
    "$request_file" "$out_dir" "$REPO_ROOT" \
    -- "${full_command[@]}" \
    || log "warning: could not write run_manifest.json"

if [ "$status" -ne 0 ]; then
    log "FAILED with exit status $status; last lines of omnetpp.log:"
    tail -n 20 "$out_dir/omnetpp.log" >&2 || true
    exit "$status"
fi
log "finished; results in $out_dir"
