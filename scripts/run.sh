#!/usr/bin/env bash
# Run one simulation scenario.
#
# OMNeT++ (Cmdenv) runs the scenario; Veins' TraCIScenarioManagerForker
# (via Plexe's PlexeScenarioManagerForker) starts SUMO and connects over TraCI.
#
# Usage:
#   scripts/run.sh [--scenario SCN-001] [--seed N] [--output-dir DIR]
#
#   --scenario   scenario id (default SCN-001; known: see scripts/lib/common.sh)
#   --seed       repetition number N >= 0 (default 0). The scenario's
#                omnetpp.ini (from Plexe) sets seed-set = ${repetition} and the
#                SUMO seed (**.seed) = ${repetition}, so N is used as both.
#   --output-dir directory for all outputs; must not exist or be empty.
#                Default: <repo>/results/<scenario>/<UTC timestamp>_seed<N>
#
# Outputs in the output directory:
#   *.vec, *.sca        OMNeT++ result files written by Plexe/Veins modules
#   omnetpp.log         Cmdenv standard output and error
#   sumo.log            SUMO message log; sumo-error.log: SUMO errors/warnings
#   run_manifest.json   scenario, seed, command, git commit, toolchain
#                       versions, input file hashes, timestamps, exit status
#
# Exit status: the opp_run exit status if it failed; 3 if opp_run succeeded
# but no result files were written; 1 for usage or environment errors; 0 only
# if the simulation finished and result files exist.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"

scenario="SCN-001"
seed="0"
out_dir=""

while [ $# -gt 0 ]; do
    case "$1" in
        --scenario)   scenario="${2:?--scenario needs a value}"; shift 2 ;;
        --seed)       seed="${2:?--seed needs a value}"; shift 2 ;;
        --output-dir) out_dir="${2:?--output-dir needs a value}"; shift 2 ;;
        -h|--help)    sed -n '2,27p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) die "unknown argument '$1' (see --help)" ;;
    esac
done

[[ "$seed" =~ ^[0-9]+$ ]] || die "--seed must be a non-negative integer, got '$seed'"
scn_dir="$(scenario_dir "$scenario")" || die "unknown scenario '$scenario' (known: $KNOWN_SCENARIOS)"
cfg="$(scenario_config "$scenario")"
sim_dir="$REPO_ROOT/$scn_dir"
[ -f "$sim_dir/omnetpp.ini" ] || die "$scn_dir/omnetpp.ini not found"

started_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
[ -n "$out_dir" ] || out_dir="$REPO_ROOT/results/$scenario/$(date -u +%Y%m%dT%H%M%SZ)_seed$seed"
if [ -e "$out_dir" ] && [ -n "$(ls -A "$out_dir" 2>/dev/null)" ]; then
    die "output directory '$out_dir' exists and is not empty"
fi
mkdir -p "$out_dir"
out_dir="$(cd "$out_dir" && pwd)"
# The SUMO command line is split on spaces by Veins, so the path must not contain any.
[[ "$out_dir" != *" "* ]] || die "output directory path must not contain spaces: '$out_dir'"

setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment (run scripts/environment_check.sh)"
command -v sumo >/dev/null 2>&1 || die "sumo not found"
command -v opp_run >/dev/null 2>&1 || die "opp_run not found"

# Select exactly one run: the requested repetition of the scenario config.
# --repeat makes repetition N exist; -r selects it.
opp_args=(
    -u Cmdenv
    -c "$cfg"
    --repeat=$((seed + 1))
    -r "\$repetition==$seed"
    --result-dir="$out_dir"
    # The value is an NED string expression, so it needs literal double quotes.
    "--*.manager.command=\"sumo --log $out_dir/sumo.log --error-log $out_dir/sumo-error.log\""
)

log "scenario $scenario (config $cfg), seed $seed"
log "output: $out_dir"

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

# Run manifest (provenance only; contains no measurements).
python3 - "$out_dir/run_manifest.json" "${opp_args[@]}" <<PY || log "warning: could not write run_manifest.json"
import hashlib, json, subprocess, sys

def git(*a):
    try:
        return subprocess.run(["git", "-c", "safe.directory=*", "-C", "$REPO_ROOT", *a],
                              capture_output=True, text=True, check=True).stdout.strip()
    except Exception:
        return None

def sha256(p):
    try:
        with open(p, "rb") as f:
            return hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return None

inputs = [
    "$scn_dir/omnetpp.ini",
    "omnetpp/simulations/baseline_cacc/omnetpp.ini",  # included by other scenarios
    "omnetpp/ned/Platooning.ned",
    "veins/configurations/config.xml",
    "sumo/configurations/freeway.sumo.cfg",
    "sumo/configurations/freeway.gui.xml",
    "sumo/networks/freeway.net.xml",
    "sumo/routes/freeway.rou.xml",
]
status_porcelain = git("status", "--porcelain")
manifest = {
    "scenario_id": "$scenario",
    "omnetpp_config": "$cfg",
    "simulation_dir": "$scn_dir",
    "repetition": $seed,
    "seed_semantics": "seed-set = repetition; SUMO --seed = repetition (from omnetpp.ini)",
    "output_dir": "$out_dir",
    "command": ["opp_run", "-l", "$VEINS_LIB", "-l", "$PLEXE_LIB", "-n", "$(ned_path)"] + sys.argv[2:],
    "source": {
        "git_commit": git("rev-parse", "HEAD"),
        "git_dirty": None if status_porcelain is None else bool(status_porcelain),
    },
    "toolchain": {
        "sumo": "$(sumo_version)",
        "omnetpp": "$(omnetpp_version)",
        "veins": "$(veins_version)",
        "plexe": "$(plexe_version)",
    },
    "inputs_sha256": {p: sha256("$REPO_ROOT/" + p) for p in inputs},
    "started_utc": "$started_utc",
    "finished_utc": "$finished_utc",
    "opp_run_exit_status": $opp_status,
    "exit_status": $status,
}
with open(sys.argv[1], "w") as f:
    json.dump(manifest, f, indent=2)
    f.write("\n")
PY

if [ "$status" -ne 0 ]; then
    log "FAILED with exit status $status; last lines of omnetpp.log:"
    tail -n 20 "$out_dir/omnetpp.log" >&2 || true
    exit "$status"
fi
log "finished; results in $out_dir"
