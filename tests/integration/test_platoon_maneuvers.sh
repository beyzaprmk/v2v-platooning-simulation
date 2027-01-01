#!/usr/bin/env bash
# Integration test: the platoon_maneuvers scenarios (src/grad) behave as documented.
#
# Runs every scenarios/requests/GRAD-*.json once (seed 0) through scripts/run.sh
# and checks that SUMO reports collisions only for GRAD-BRAKING-NO-V2V, that the
# join ends in the order 0 3 1 2, and that the leaving cars leave.
#
# Usage (inside the toolchain environment): tests/integration/test_platoon_maneuvers.sh
# Exit status: 0 pass, 1 fail or error. Takes well under a minute.
set -euo pipefail

# shellcheck source=../../scripts/lib/common.sh
source "$(dirname "$0")/../../scripts/lib/common.sh"

out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"$REPO_ROOT/scripts/build_library.sh" > "$out/build.log" 2>&1 || { tail -n 20 "$out/build.log" >&2; die "build failed"; }

run_one() {
    local id; id="$(basename "$1" .json)"
    sed "s#\"output_dir\": \"[^\"]*\"#\"output_dir\": \"$2/$id\"#" "$1" > "$2/$id.json"
    "$REPO_ROOT/scripts/run.sh" --request "$2/$id.json" > "$2/$id.log" 2>&1 || { tail -n 20 "$2/$id.log" >&2; exit 1; }
}
export -f run_one
export REPO_ROOT
printf '%s\n' "$REPO_ROOT"/scenarios/requests/GRAD-*.json | xargs -P 4 -I{} bash -c 'run_one "$1" "$2"' _ {} "$out" \
    || die "a scenario failed to run"

python3 - "$out" <<'PY'
import glob, os, re, sys
import xml.etree.ElementTree as ET
failed = 0
def check(ok, text):
    global failed
    print(("  [PASS] " if ok else "  [FAIL] ") + text)
    failed |= not ok
def last_order(run):
    """Cars per road at the last time step that has cars, front first."""
    roads = {}
    for _, el in ET.iterparse(glob.glob(run + "/*-fcd.xml")[0]):
        if el.tag == "timestep":
            cars = el.findall("vehicle")
            if cars:
                roads = {}
                for v in sorted(cars, key=lambda v: -float(v.get("x"))):
                    roads.setdefault(v.get("lane"), []).append(v.get("id").split(".")[-1])
            el.clear()
    return roads
runs = {os.path.basename(p)[5:]: p for p in glob.glob(sys.argv[1] + "/GRAD-*") if os.path.isdir(p)}
check(len(runs) == 11, f"{len(runs)} of 11 scenarios ran")
for name, run in sorted(runs.items()):
    hits = len(re.findall("<collision ", open(glob.glob(run + "/*-collisions.xml")[0]).read()))
    check((hits > 0) == (name == "BRAKING-NO-V2V"), f"{name}: {'collisions' if hits else 'no collisions'}")
check(["0", "3", "1", "2"] in last_order(runs["JOIN-MIDDLE"]).values(), "JOIN-MIDDLE: final order 0 3 1 2")
check(["0", "1", "2", "3"] in last_order(runs["JOIN-BACK"]).values(), "JOIN-BACK: final order 0 1 2 3")
check(["0", "2", "3"] in last_order(runs["LEAVE-MIDDLE"]).values(), "LEAVE-MIDDLE: car 1 left, 0 2 3 remain")
check([c for c in last_order(runs["LEAVE-EXIT"]).items() if c[0].startswith("offramp")] == [("offramp_0", ["2"])], "LEAVE-EXIT: only car 2 on the off-ramp")
sys.exit(1 if failed else 0)
PY
echo "PASS: platoon maneuvers"
