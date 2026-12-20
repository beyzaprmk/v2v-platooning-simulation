# Shared environment setup for scripts/*.sh. Source it; do not execute it.
#
# Toolchain locations default to those of the sumo-project container image.
# Override them with SUMO_HOME, OMNETPP_ROOT, VEINS_HOME and PLEXE_HOME.
#
# The versions below are the ones this repository's scenarios were taken from
# and verified with. A mismatch is an error unless V2V_ALLOW_VERSION_MISMATCH=1.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

SUMO_HOME="${SUMO_HOME:-/opt/sumo-1.22.0}"
OMNETPP_ROOT="${OMNETPP_ROOT:-/opt/omnetpp-6.2.0}"
VEINS_HOME="${VEINS_HOME:-/opt/veins-5.3.1}"
PLEXE_HOME="${PLEXE_HOME:-/opt/plexe-3.2}"
export SUMO_HOME OMNETPP_ROOT VEINS_HOME PLEXE_HOME

EXPECTED_SUMO_VERSION="1.22.0"
EXPECTED_OMNETPP_VERSION="6.2.0"
EXPECTED_VEINS_VERSION="5.3.1"
EXPECTED_PLEXE_VERSION="3.2"

# Scenario registry: scenario id -> directory (relative to REPO_ROOT) and
# OMNeT++ configuration name. Only scenarios listed here can be built or run.
scenario_dir() {
    case "$1" in
        SCN-001) echo "omnetpp/simulations/baseline_cacc" ;;
        WP3-SYNC-ACC|WP3-LEADER-BRAKING) echo "omnetpp/simulations/cacc_leader_maneuvers" ;;
        *) return 1 ;;
    esac
}
scenario_config() {
    case "$1" in
        SCN-001) echo "BaselineCACC" ;;
        WP3-SYNC-ACC) echo "SinusoidalCACC" ;;
        WP3-LEADER-BRAKING) echo "BrakingCACC" ;;
        *) return 1 ;;
    esac
}
KNOWN_SCENARIOS="SCN-001 WP3-SYNC-ACC WP3-LEADER-BRAKING"

die() { echo "$(basename "$0"): error: $*" >&2; exit 1; }
log() { echo "$(basename "$0"): $*" >&2; }

# Put SUMO and OMNeT++ on PATH. The OMNeT++ setenv script is sourced quietly;
# it does not install or modify anything.
setup_toolchain_env() {
    [ -d "$SUMO_HOME/bin" ] || return 1
    PATH="$SUMO_HOME/bin:$PATH"
    [ -f "$OMNETPP_ROOT/setenv" ] || return 1
    pushd "$OMNETPP_ROOT" >/dev/null || return 1
    # OMNeT++'s setenv reads unset variables (e.g. IN_NIX_SHELL), which aborts
    # a caller running with "set -u"; disable nounset only while sourcing it.
    local had_nounset=0
    case "$-" in *u*) had_nounset=1; set +u ;; esac
    # shellcheck disable=SC1091
    source ./setenv -q >/dev/null 2>&1
    local rc=$?
    [ "$had_nounset" -eq 1 ] && set -u
    popd >/dev/null || return 1
    export PATH
    return $rc
}

# Version probes. Each prints the version string, or nothing if not found.
sumo_version()    { command -v sumo >/dev/null 2>&1 && sumo --version 2>/dev/null | head -n 1 | sed -n 's/.*Version \([0-9][0-9.]*\).*/\1/p'; }
omnetpp_version() { command -v opp_run >/dev/null 2>&1 && opp_run -v 2>/dev/null | sed -n 's/^Version: \([0-9][0-9.]*\),.*/\1/p' | head -n 1; }
veins_version()   { [ -x "$VEINS_HOME/print-veins-version" ] && (cd "$VEINS_HOME" && ./print-veins-version 2>/dev/null); }
plexe_version()   { [ -x "$PLEXE_HOME/print-plexe-version" ] && (cd "$PLEXE_HOME" && ./print-plexe-version 2>/dev/null); }

VEINS_LIB="$VEINS_HOME/src/veins"
PLEXE_LIB="$PLEXE_HOME/src/plexe"

# NED search path: Veins, Plexe, and this repository's NED folder.
ned_path() { echo "$VEINS_HOME/src/veins;$PLEXE_HOME/src/plexe;$REPO_ROOT/omnetpp/ned"; }

# opp_run with the Veins and Plexe libraries and NED folders, the same set
# that Plexe's own bin/plexe_run uses, plus this repository's NED folder.
opp_run_plexe() {
    opp_run -l "$VEINS_LIB" -l "$PLEXE_LIB" -n "$(ned_path)" \
        --image-path="$VEINS_HOME/images;$PLEXE_HOME/images" "$@"
}
