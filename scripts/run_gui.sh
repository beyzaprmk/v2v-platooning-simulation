#!/usr/bin/env bash
# Watch one platoon_maneuvers configuration in Qtenv and sumo-gui.
# For looking at a scenario only: use scripts/run.sh for runs that are kept.
#
# Usage: scripts/run_gui.sh <config>      e.g. scripts/run_gui.sh JoinMiddle
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(dirname "$0")/lib/common.sh"
config="${1:?usage: run_gui.sh <config>, e.g. JoinMiddle}"
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment (run scripts/environment_check.sh)"
grad_lib_built || die "project library not built; run scripts/build_library.sh first"

cd "$REPO_ROOT/omnetpp/simulations/platoon_maneuvers"
mkdir -p results
opp_run_plexe -u Qtenv -c "$config" \
    '--*.manager.command="sumo-gui"' '--*.manager.ignoreGuiCommands=false'
