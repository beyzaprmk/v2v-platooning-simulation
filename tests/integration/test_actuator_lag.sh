#!/usr/bin/env bash
# Integration test: first-order actuator lag of the SUMO CC model is active.
#
# Runs the leader-braking scenario (BrakingCACC) for 12 s with a per-step SUMO
# FCD trace, then checks that the leader's acceleration after the step command
# u = -brakingDeceleration follows
#     a[k+1] - u = r * (a[k] - u),   r = tau / (tau + dt)
# which is SUMO FirstOrderLagModel (alpha = dt / (tau + dt)).
# tau, dt and u are the scenario's configured values (engineTau = 0.5 s,
# SUMO step 0.01 s, brakingDeceleration = 8 m/s^2).
#
# Usage (inside the toolchain environment): tests/integration/test_actuator_lag.sh
# Exit status: 0 pass, 1 fail or error.
set -euo pipefail

# shellcheck source=../../scripts/lib/common.sh
source "$(dirname "$0")/../../scripts/lib/common.sh"
setup_toolchain_env || die "cannot set up SUMO/OMNeT++ environment"

out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT

(cd "$REPO_ROOT/omnetpp/simulations/cacc_leader_maneuvers" && opp_run_plexe -u Cmdenv -c BrakingCACC -r 0 \
    --result-dir="$out" --sim-time-limit=12s \
    "--*.manager.command=\"sumo --fcd-output $out/fcd.xml --fcd-output.acceleration true --precision 6\"") \
    > "$out/omnetpp.log" 2>&1 || { tail -n 20 "$out/omnetpp.log" >&2; die "simulation failed"; }

python3 - "$out/fcd.xml" <<'PY'
import math, re, sys
TAU, DT, U, LEADER = 0.5, 0.01, -8.0, "vtypeauto.0"
# FCD values have 6 significant digits; 1e-5 bounds the resulting error of r.
TOL = 1e-5
acc, t = [], None
for line in open(sys.argv[1]):
    m = re.search(r'<timestep time="([\d.]+)"', line)
    if m:
        t = float(m.group(1))
        continue
    m = re.search(r'<vehicle id="%s".*?acceleration="([-\d.]+)"' % re.escape(LEADER), line)
    if m:
        acc.append((t, float(m.group(1))))
start = next((i for i, (_, a) in enumerate(acc) if a < -1e-6), None)
if start is None:
    sys.exit("FAIL: leader never decelerated")
window = acc[start - 1:start + 61]
r = [(window[i + 1][1] - U) / (window[i][1] - U) for i in range(len(window) - 1)]
r_folm, r_exact = TAU / (TAU + DT), math.exp(-DT / TAU)
dev = max(abs(x - r_folm) for x in r)
print(f"braking onset t={acc[start][0]:.2f}s, first a={acc[start][1]:.5f} m/s^2, steps={len(r)}")
print(f"r measured: min={min(r):.6f} max={max(r):.6f}; tau/(tau+dt)={r_folm:.6f}; exp(-dt/tau)={r_exact:.6f}")
print(f"max |r - tau/(tau+dt)| = {dev:.2e} (tolerance {TOL:.0e})")
if dev > TOL:
    sys.exit("FAIL: acceleration does not follow the first-order lag tau/(tau+dt)")
print("PASS: first-order actuator lag active (SUMO FirstOrderLagModel, alpha = dt/(tau+dt))")
PY
