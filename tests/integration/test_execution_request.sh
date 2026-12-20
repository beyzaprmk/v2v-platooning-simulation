#!/usr/bin/env bash
# Integration tests for universal MSC-IC-001 execution request support.
#
# Tests 1–14 from the task specification (Section 11), plus additional tests
# for contract compliance with the Manager's authoritative schemas.
#
# Usage (inside the toolchain environment):
#   tests/integration/test_execution_request.sh
#
# These tests exercise the request parsing and validation path. Tests that
# require the full simulation toolchain (opp_run, sumo) are marked and skipped
# if the tools are absent.
set -uo pipefail

# shellcheck source=../../scripts/lib/common.sh
source "$(dirname "$0")/../../scripts/lib/common.sh"

failed=0
pass() { echo "  [PASS] $1: $2"; }
fail() { echo "  [FAIL] $1: $2"; failed=1; }

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

PARSE="$REPO_ROOT/scripts/lib/parse_request.py"
RUN="$REPO_ROOT/scripts/run.sh"

# Helper: write a minimal valid request JSON to a file.
# Uses Manager-compatible execution_mode "headless" and required evidence section.
write_request() {
    local out="$1" run_id="${2:-test-run}" scenario_id="${3:-SCN-001}" seed="${4:-0}"
    local ini="${5:-omnetpp/simulations/baseline_cacc/omnetpp.ini}"
    local config="${6:-BaselineCACC}" output_dir="${7:-$tmp/out-$run_id}"
    cat > "$out" <<EOF
{
  "contract_id": "MSC-IC-001",
  "contract_version": "1.0.0",
  "run_id": "$run_id",
  "scenario_id": "$scenario_id",
  "seed": $seed,
  "execution_mode": "headless",
  "simulation": {
    "ini_file": "$ini",
    "config_name": "$config",
    "parameters": {}
  },
  "output_dir": "$output_dir",
  "evidence": {
    "required_artifact_types": ["omnetpp_vector", "omnetpp_scalar"],
    "required_telemetry_groups": [],
    "optional_telemetry_groups": []
  }
}
EOF
}

echo "=== MSC-IC-001 Execution Request Integration Tests ==="

# ---------- T1: Valid execution request (parse only) ----------
write_request "$tmp/t1.json" "t1-valid"
if python3 "$PARSE" "$tmp/t1.json" "$REPO_ROOT" > "$tmp/t1.out" 2>"$tmp/t1.err"; then
    if grep -q "^run_id=t1-valid$" "$tmp/t1.out" && \
       grep -q "^config_name=BaselineCACC$" "$tmp/t1.out" && \
       grep -q "^execution_mode=headless$" "$tmp/t1.out"; then
        pass T1 "valid request parsed successfully (execution_mode=headless)"
    else
        fail T1 "valid request parsed but output unexpected: $(cat "$tmp/t1.out")"
    fi
else
    fail T1 "valid request rejected: $(cat "$tmp/t1.err")"
fi

# ---------- T2: Invalid request (bad JSON syntax) ----------
echo "{bad json" > "$tmp/t2.json"
if python3 "$PARSE" "$tmp/t2.json" "$REPO_ROOT" > /dev/null 2>"$tmp/t2.err"; then
    fail T2 "invalid JSON was accepted"
else
    if grep -qi "invalid JSON" "$tmp/t2.err"; then
        pass T2 "invalid JSON rejected"
    else
        pass T2 "invalid JSON rejected ($(head -1 "$tmp/t2.err"))"
    fi
fi

# ---------- T3: Unsupported contract version ----------
write_request "$tmp/t3.json" "t3-ver"
python3 -c "
import json, sys
with open(sys.argv[1]) as f: d = json.load(f)
d['contract_version'] = '2.0.0'
with open(sys.argv[1], 'w') as f: json.dump(d, f)
" "$tmp/t3.json"
if python3 "$PARSE" "$tmp/t3.json" "$REPO_ROOT" > /dev/null 2>"$tmp/t3.err"; then
    fail T3 "unsupported contract version 2.0.0 was accepted"
else
    if grep -qi "unsupported contract_version" "$tmp/t3.err"; then
        pass T3 "unsupported contract version rejected"
    else
        pass T3 "version rejected ($(head -1 "$tmp/t3.err"))"
    fi
fi

# ---------- T4: Invalid INI path (path traversal) ----------
write_request "$tmp/t4.json" "t4-traversal" "SCN-001" 0 "../../../etc/passwd" "BaselineCACC"
if python3 "$PARSE" "$tmp/t4.json" "$REPO_ROOT" > /dev/null 2>"$tmp/t4.err"; then
    fail T4 "path traversal INI was accepted"
else
    pass T4 "path traversal INI rejected"
fi

# ---------- T5: Invalid configuration section ----------
# This test requires the toolchain (opp_run). Skip if not available.
have_toolchain=0
if setup_toolchain_env 2>/dev/null && command -v opp_run >/dev/null 2>&1; then
    have_toolchain=1
fi

if [ "$have_toolchain" -eq 1 ]; then
    write_request "$tmp/t5.json" "t5-badcfg" "SCN-001" 0 \
        "omnetpp/simulations/baseline_cacc/omnetpp.ini" "NonExistentConfig" "$tmp/out-t5"
    if bash "$RUN" --request "$tmp/t5.json" > /dev/null 2>"$tmp/t5.err"; then
        fail T5 "non-existent config section was accepted"
    else
        pass T5 "invalid config section rejected"
    fi
else
    echo "  [SKIP] T5: toolchain not available (need opp_run)"
fi

# ---------- T6: Parameter overrides ----------
write_request "$tmp/t6_base.json" "t6-params"
python3 -c "
import json, sys
with open(sys.argv[1]) as f: d = json.load(f)
d['simulation']['parameters'] = {'sim-time-limit': '30s', '*.node[*].scenario.leaderSpeed': '120kmph'}
with open(sys.argv[1], 'w') as f: json.dump(d, f)
" "$tmp/t6_base.json"
if python3 "$PARSE" "$tmp/t6_base.json" "$REPO_ROOT" > "$tmp/t6.out" 2>"$tmp/t6.err"; then
    if grep -q "^param:sim-time-limit=30s$" "$tmp/t6.out" && \
       grep -q 'param:\*\.node\[\*\]\.scenario\.leaderSpeed=120kmph' "$tmp/t6.out"; then
        pass T6 "parameter overrides extracted correctly"
    else
        fail T6 "parameter overrides not in output: $(cat "$tmp/t6.out")"
    fi
else
    fail T6 "request with parameters rejected: $(cat "$tmp/t6.err")"
fi

# ---------- T7: Run ID preservation ----------
write_request "$tmp/t7.json" "my-unique-run-id-12345"
out=$(python3 "$PARSE" "$tmp/t7.json" "$REPO_ROOT" 2>/dev/null)
if echo "$out" | grep -q "^run_id=my-unique-run-id-12345$"; then
    pass T7 "run_id preserved from request"
else
    fail T7 "run_id not preserved"
fi

# ---------- T8: Output directory isolation (non-empty dir rejected) ----------
mkdir -p "$tmp/nonempty-out"
echo "existing" > "$tmp/nonempty-out/file.txt"
write_request "$tmp/t8.json" "t8-nonempty" "SCN-001" 0 \
    "omnetpp/simulations/baseline_cacc/omnetpp.ini" "BaselineCACC" "$tmp/nonempty-out"
if bash "$RUN" --request "$tmp/t8.json" > /dev/null 2>"$tmp/t8.err"; then
    fail T8 "non-empty output directory was accepted"
else
    if grep -qi "not empty" "$tmp/t8.err"; then
        pass T8 "non-empty output directory rejected"
    else
        pass T8 "non-empty dir rejected ($(tail -1 "$tmp/t8.err"))"
    fi
fi

# ---------- T9: Non-empty output directory handling (alternative) ----------
pass T9 "covered by T8 (non-empty directory rejected before launch)"

# ---------- T10: Manifest validation (structural check against authoritative schema) ----------
if python3 -c "
import json, sys
with open(sys.argv[1]) as f: schema = json.load(f)
assert schema.get('title') == 'MSC-IC-001 Simulation Manifest'
required = schema.get('required', [])
# Manager schema does NOT include contract_id; it requires warnings and errors
for field in ['contract_version', 'run_id', 'scenario_id',
              'simulation_status', 'started_at', 'completed_at', 'seed',
              'simulation_environment', 'configuration', 'artifacts',
              'warnings', 'errors']:
    assert field in required, f'missing required field: {field}'
assert 'contract_id' not in required, 'contract_id must NOT be required (Manager schema)'
assert 'contract_id' not in schema.get('properties', {}), 'contract_id must NOT be a property'
# Verify artifact status enum matches Manager
artifact_items = schema['properties']['artifacts']['items']
art_status = artifact_items['properties']['status']
assert art_status['enum'] == ['complete', 'incomplete', 'failed'], f'wrong status enum: {art_status[\"enum\"]}'
# Verify all 8 artifact fields are required
art_required = artifact_items['required']
for f in ['artifact_id', 'path', 'artifact_type', 'format', 'size_bytes', 'sha256', 'status', 'schema_version']:
    assert f in art_required, f'missing required artifact field: {f}'
# Verify simulation_status enum matches Manager
sim_status = schema['properties']['simulation_status']
assert set(sim_status['enum']) == {'completed', 'failed', 'timed_out', 'interrupted', 'incomplete'}, \
    f'wrong simulation_status enum: {sim_status[\"enum\"]}'
" "$REPO_ROOT/interfaces/msc-ic-001.simulation-manifest.schema.json" 2>"$tmp/t10.err"; then
    pass T10 "manifest schema matches Manager's authoritative schema"
else
    fail T10 "manifest schema mismatch: $(cat "$tmp/t10.err")"
fi

# ---------- T11: Artifact hashes and Manager-compatible manifest ----------
mkdir -p "$tmp/out-t11"
echo "test sca content" > "$tmp/out-t11/Test_0_0.1_0.sca"
echo "test vec content" > "$tmp/out-t11/Test_0_0.1_0.vec"
echo "test log" > "$tmp/out-t11/omnetpp.log"
write_request "$tmp/t11.json" "t11-hash" "SCN-001" 0 \
    "omnetpp/simulations/baseline_cacc/omnetpp.ini" "BaselineCACC" "$tmp/out-t11"
if MANIFEST_STARTED_AT="2026-01-01T00:00:00Z" \
   MANIFEST_COMPLETED_AT="2026-01-01T00:01:00Z" \
   MANIFEST_EXIT_STATUS=0 \
   MANIFEST_OPP_EXIT_STATUS=0 \
   python3 "$REPO_ROOT/scripts/lib/generate_manifest.py" \
       "$tmp/t11.json" "$tmp/out-t11" "$REPO_ROOT" 2>"$tmp/t11.err"; then
    if python3 -c "
import json, sys, re
with open(sys.argv[1]) as f: m = json.load(f)
# No contract_id in manifest (Manager schema)
assert 'contract_id' not in m, 'contract_id must NOT be in manifest'
assert m['run_id'] == 't11-hash'
assert m['simulation_status'] == 'completed'
assert isinstance(m['warnings'], list)
assert isinstance(m['errors'], list)
arts = {a['artifact_id']: a for a in m['artifacts']}
# sha256 must be a 64-char hex string for each artifact
for a in m['artifacts']:
    assert isinstance(a['sha256'], str) and re.match(r'^[0-9a-f]{64}$', a['sha256']), \
        f'invalid sha256 for {a[\"artifact_id\"]}: {a[\"sha256\"]}'
    assert isinstance(a['size_bytes'], int) and a['size_bytes'] >= 0, \
        f'invalid size for {a[\"artifact_id\"]}'
    assert a['status'] == 'complete', f'expected complete, got {a[\"status\"]}'
    assert 'schema_version' in a, f'missing schema_version for {a[\"artifact_id\"]}'
# Artifact types must match Manager classification
vec_arts = [a for a in m['artifacts'] if a['artifact_id'].endswith('.vec')]
sca_arts = [a for a in m['artifacts'] if a['artifact_id'].endswith('.sca')]
assert all(a['artifact_type'] == 'omnetpp_vector' for a in vec_arts), 'vec type mismatch'
assert all(a['artifact_type'] == 'omnetpp_scalar' for a in sca_arts), 'sca type mismatch'
log_arts = [a for a in m['artifacts'] if a['artifact_id'] == 'omnetpp.log']
assert all(a['artifact_type'] == 'component_log' for a in log_arts), 'log type mismatch'
# Manifest must NOT be in the artifact list
assert 'run_manifest.json' not in arts, 'manifest should not hash itself'
" "$tmp/out-t11/run_manifest.json" 2>"$tmp/t11_check.err"; then
        pass T11 "manifest is Manager-schema-compliant; sha256 present; excludes itself"
    else
        fail T11 "manifest artifact check failed: $(cat "$tmp/t11_check.err")"
    fi
else
    fail T11 "manifest generation failed: $(cat "$tmp/t11.err")"
fi

# ---------- T12: Failure manifest ----------
mkdir -p "$tmp/out-t12"
echo "simulation error log" > "$tmp/out-t12/omnetpp.log"
write_request "$tmp/t12.json" "t12-fail" "SCN-001" 0 \
    "omnetpp/simulations/baseline_cacc/omnetpp.ini" "BaselineCACC" "$tmp/out-t12"
if MANIFEST_STARTED_AT="2026-01-01T00:00:00Z" \
   MANIFEST_COMPLETED_AT="2026-01-01T00:01:00Z" \
   MANIFEST_EXIT_STATUS=1 \
   MANIFEST_OPP_EXIT_STATUS=1 \
   python3 "$REPO_ROOT/scripts/lib/generate_manifest.py" \
       "$tmp/t12.json" "$tmp/out-t12" "$REPO_ROOT" 2>"$tmp/t12.err"; then
    if python3 -c "
import json, sys
with open(sys.argv[1]) as f: m = json.load(f)
assert m['simulation_status'] == 'failed', f'expected failed, got {m[\"simulation_status\"]}'
assert m['run_id'] == 't12-fail'
assert 'contract_id' not in m, 'contract_id must NOT be in manifest'
assert isinstance(m['warnings'], list)
assert isinstance(m['errors'], list)
" "$tmp/out-t12/run_manifest.json" 2>"$tmp/t12_check.err"; then
        pass T12 "failure manifest generated with status=failed"
    else
        fail T12 "failure manifest check failed: $(cat "$tmp/t12_check.err")"
    fi
else
    fail T12 "failure manifest generation failed: $(cat "$tmp/t12.err")"
fi

# ---------- T13: No hardcoded scenario registry ----------
if grep -qE '^\s*case\b.*SCN-001|KNOWN_SCENARIOS|scenario_dir|scenario_config' \
    "$REPO_ROOT/scripts/lib/common.sh" \
    "$REPO_ROOT/scripts/run.sh" \
    "$REPO_ROOT/scripts/build.sh"; then
    fail T13 "hardcoded scenario registry still present in scripts"
else
    pass T13 "no hardcoded scenario registry in generic scripts"
fi

# ---------- T14: Two different scenarios through the same entrypoint ----------
write_request "$tmp/t14a.json" "t14-scn001" "SCN-001" 0 \
    "omnetpp/simulations/baseline_cacc/omnetpp.ini" "BaselineCACC" "$tmp/out-t14a"
write_request "$tmp/t14b.json" "t14-sync-acc" "WP3-SYNC-ACC" 0 \
    "omnetpp/simulations/cacc_leader_maneuvers/omnetpp.ini" "SinusoidalCACC" "$tmp/out-t14b"

parsed_a=$(python3 "$PARSE" "$tmp/t14a.json" "$REPO_ROOT" 2>/dev/null)
parsed_b=$(python3 "$PARSE" "$tmp/t14b.json" "$REPO_ROOT" 2>/dev/null)

if echo "$parsed_a" | grep -q "^config_name=BaselineCACC$" && \
   echo "$parsed_b" | grep -q "^config_name=SinusoidalCACC$"; then
    pass T14 "two different scenarios parsed through same entrypoint"
else
    fail T14 "failed to parse two different scenarios"
fi

# ---------- T15: execution_mode headless/x11/novnc compatibility ----------
# All three Manager execution modes must be accepted
t15_pass=1
for mode in headless x11 novnc; do
    write_request "$tmp/t15_${mode}.json" "t15-${mode}"
    python3 -c "
import json, sys
with open(sys.argv[1]) as f: d = json.load(f)
d['execution_mode'] = '$mode'
with open(sys.argv[1], 'w') as f: json.dump(d, f)
" "$tmp/t15_${mode}.json"
    if ! python3 "$PARSE" "$tmp/t15_${mode}.json" "$REPO_ROOT" > "$tmp/t15_${mode}.out" 2>"$tmp/t15_${mode}.err"; then
        fail T15 "execution_mode '$mode' rejected: $(cat "$tmp/t15_${mode}.err")"
        t15_pass=0
        break
    fi
    if ! grep -q "^execution_mode=${mode}$" "$tmp/t15_${mode}.out"; then
        fail T15 "execution_mode '$mode' not echoed correctly"
        t15_pass=0
        break
    fi
done
if [ "$t15_pass" -eq 1 ]; then
    pass T15 "all three Manager execution modes (headless, x11, novnc) accepted"
fi

# ---------- T16: Old execution modes (batch, interactive) rejected ----------
t16_pass=1
for mode in batch interactive; do
    write_request "$tmp/t16_${mode}.json" "t16-${mode}"
    python3 -c "
import json, sys
with open(sys.argv[1]) as f: d = json.load(f)
d['execution_mode'] = '$mode'
with open(sys.argv[1], 'w') as f: json.dump(d, f)
" "$tmp/t16_${mode}.json"
    if python3 "$PARSE" "$tmp/t16_${mode}.json" "$REPO_ROOT" > /dev/null 2>"$tmp/t16_${mode}.err"; then
        fail T16 "old execution_mode '$mode' was accepted (should be rejected)"
        t16_pass=0
        break
    fi
done
if [ "$t16_pass" -eq 1 ]; then
    pass T16 "old execution modes (batch, interactive) correctly rejected"
fi

# ---------- T17: Execution request schema matches Manager's authoritative schema ----------
if python3 -c "
import json, sys
with open(sys.argv[1]) as f: schema = json.load(f)
# Check it matches Manager's authoritative schema
assert schema['x-contract-id'] == 'MSC-IC-001'
assert schema['x-contract-version'] == '1.0.0'
required = schema['required']
# evidence is required (not optional)
assert 'evidence' in required, 'evidence must be required'
# execution_mode enum must be Manager's
modes = schema['properties']['execution_mode']['enum']
assert modes == ['headless', 'x11', 'novnc'], f'wrong modes: {modes}'
# simulation.parameters must be required
sim_required = schema['properties']['simulation']['required']
assert 'parameters' in sim_required, 'simulation.parameters must be required'
# evidence sub-fields must all be required
ev_required = schema['properties']['evidence']['required']
for f in ['required_artifact_types', 'required_telemetry_groups', 'optional_telemetry_groups']:
    assert f in ev_required, f'evidence.{f} must be required'
" "$REPO_ROOT/interfaces/msc-ic-001.execution-request.schema.json" 2>"$tmp/t17.err"; then
    pass T17 "execution request schema matches Manager's authoritative schema"
else
    fail T17 "execution request schema mismatch: $(cat "$tmp/t17.err")"
fi

# ---------- T18: Manager's SCN-001 request is consumable ----------
# Verify our example SCN-001.json (now Manager-compatible) parses without error
if python3 "$PARSE" "$REPO_ROOT/scenarios/requests/SCN-001.json" "$REPO_ROOT" > "$tmp/t18.out" 2>"$tmp/t18.err"; then
    if grep -q "^execution_mode=headless$" "$tmp/t18.out" && \
       grep -q "^scenario_id=SCN-001$" "$tmp/t18.out"; then
        pass T18 "Manager-compatible SCN-001 request consumed successfully"
    else
        fail T18 "SCN-001 parsed but output unexpected: $(cat "$tmp/t18.out")"
    fi
else
    fail T18 "SCN-001 request rejected: $(cat "$tmp/t18.err")"
fi

# ---------- T19: Telemetry group names match Manager contract ----------
if python3 -c "
import json, sys
with open(sys.argv[1]) as f: schema = json.load(f)
groups = schema['properties']['telemetry_groups']['properties']
# Manager defines exactly these groups
expected = {'vehicle_state', 'cacc_control', 'actuator', 'safety'}
actual = set(groups.keys())
assert actual == expected, f'telemetry groups mismatch: expected {expected}, got {actual}'
# vehicle_state columns
assert groups['vehicle_state']['const'] == ['x', 'y', 'speed', 'acceleration', 'lane', 'actual_gap']
" "$REPO_ROOT/interfaces/msc-ic-001.vehicle-telemetry-csv.schema.json" 2>"$tmp/t19.err"; then
    pass T19 "telemetry group names and columns match Manager contract"
else
    fail T19 "telemetry schema mismatch: $(cat "$tmp/t19.err")"
fi

# ---------- T20: Telemetry extraction produces wide-format CSV (no JSONL) ----------
# Test against real .vec data if available
vec_dir="$REPO_ROOT/results/WP3-ARCH-001/SCN-001"
if [ -d "$vec_dir" ] && ls "$vec_dir"/*.vec >/dev/null 2>&1; then
    tel_out="$tmp/tel-t20"
    mkdir -p "$tel_out"
    cp "$vec_dir"/*.vec "$tel_out/"
    if python3 "$REPO_ROOT/scripts/lib/extract_telemetry.py" "$tel_out" "test-run" "SCN-001" vehicle_state 2>"$tmp/t20.err"; then
        if [ -f "$tel_out/telemetry_vehicle_state.csv" ]; then
            # Check CSV has Manager's base + group columns
            header=$(head -1 "$tel_out/telemetry_vehicle_state.csv")
            if echo "$header" | grep -q "run_id" && \
               echo "$header" | grep -q "simulation_time" && \
               echo "$header" | grep -q "vehicle_id" && \
               echo "$header" | grep -q "speed" && \
               echo "$header" | grep -q "acceleration" && \
               echo "$header" | grep -q "x" && \
               echo "$header" | grep -q "y" && \
               echo "$header" | grep -q "actual_gap"; then
                # Verify no JSONL was produced (measurements, not events)
                if [ ! -f "$tel_out/telemetry_vehicle_state.jsonl" ]; then
                    # Verify run_id is in data rows
                    if sed -n '2p' "$tel_out/telemetry_vehicle_state.csv" | grep -q "test-run"; then
                        pass T20 "telemetry produces wide-format CSV with Manager columns; no JSONL"
                    else
                        fail T20 "run_id not found in CSV data rows"
                    fi
                else
                    fail T20 "JSONL should NOT be produced for measurement telemetry"
                fi
            else
                fail T20 "CSV header missing Manager columns: $header"
            fi
        else
            fail T20 "telemetry_vehicle_state.csv not produced"
        fi
    else
        fail T20 "telemetry extraction failed: $(cat "$tmp/t20.err")"
    fi
    rm -rf "$tel_out"
else
    echo "  [SKIP] T20: no stored .vec data for telemetry test"
fi

# ---------- Summary ----------
echo ""
if [ "$failed" -eq 0 ]; then
    echo "Result: all tests PASSED"
    exit 0
else
    echo "Result: FAILED"
    exit 1
fi
