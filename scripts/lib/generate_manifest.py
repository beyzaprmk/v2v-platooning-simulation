#!/usr/bin/env python3
"""Generate an MSC-IC-001 simulation manifest.

Usage:
    generate_manifest.py <request.json> <output_dir> <repo_root> [-- cmd_arg ...]

Environment variables (set by run.sh):
    MANIFEST_STARTED_AT       ISO-8601 UTC (e.g. 2026-01-15T10:30:00Z)
    MANIFEST_COMPLETED_AT     ISO-8601 UTC (null if simulation was interrupted)
    MANIFEST_EXIT_STATUS      final exit code (integer)
    MANIFEST_OPP_EXIT_STATUS  opp_run exit code (integer)

Produces run_manifest.json in <output_dir> conforming to the authoritative
MSC-IC-001 v1.0.0 simulation_manifest schema (no contract_id field; artifact
status values: complete/incomplete/failed; size_bytes and sha256 always present).
"""
import hashlib
import json
import os
import re
import subprocess
import sys


def git(*args, repo_root="."):
    try:
        return subprocess.run(
            ["git", "-c", "safe.directory=*", "-C", repo_root, *args],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
    except Exception:
        return None


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def file_size(path):
    return os.path.getsize(path)


def tool_version(cmd, pattern):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=10).stdout
        m = re.search(pattern, out, re.M)
        return m.group(1) if m else None
    except Exception:
        return None


def script_version(env_var, default_dir, script_name):
    path = os.path.join(os.environ.get(env_var, default_dir), script_name)
    if os.path.isfile(path):
        try:
            return subprocess.run(
                [path], capture_output=True, text=True, check=True,
                cwd=os.path.dirname(path), timeout=10,
            ).stdout.strip()
        except Exception:
            pass
    return None


ARTIFACT_TYPE_MAP = {
    ".vec": ("omnetpp_vector", "omnetpp-vec-v3"),
    ".vci": ("omnetpp_vector_index", "omnetpp-vci"),
    ".sca": ("omnetpp_scalar", "omnetpp-sca-v3"),
}
ARTIFACT_NAME_MAP = {
    "omnetpp.log": ("component_log", "text/plain"),
    "sumo.log": ("component_log", "text/plain"),
    "sumo-error.log": ("component_log", "text/plain"),
}


def discover_artifacts(output_dir, opp_exit_status):
    artifacts = []
    for entry in sorted(os.listdir(output_dir)):
        full = os.path.join(output_dir, entry)
        if not os.path.isfile(full) or entry == "run_manifest.json":
            continue
        _, ext = os.path.splitext(entry)
        if ext in ARTIFACT_TYPE_MAP:
            atype, fmt = ARTIFACT_TYPE_MAP[ext]
        elif entry in ARTIFACT_NAME_MAP:
            atype, fmt = ARTIFACT_NAME_MAP[entry]
        elif ext == ".csv":
            atype, fmt = "csv_telemetry", "text/csv"
        elif ext == ".jsonl":
            atype, fmt = "jsonl_event_log", "application/x-ndjson"
        else:
            atype, fmt = "other", ext.lstrip(".") or "unknown"
        size = file_size(full)
        digest = sha256_file(full)
        status = "complete"
        if opp_exit_status != 0 and atype in ("omnetpp_vector", "omnetpp_scalar", "omnetpp_vector_index"):
            status = "incomplete"
        artifacts.append({
            "artifact_id": entry,
            "path": entry,
            "artifact_type": atype,
            "format": fmt,
            "size_bytes": size,
            "sha256": digest,
            "status": status,
            "schema_version": None,
        })
    return artifacts


def main():
    if len(sys.argv) < 4:
        print("usage: generate_manifest.py <request.json> <output_dir> <repo_root> [-- cmd ...]",
              file=sys.stderr)
        sys.exit(1)
    request_path, output_dir, repo_root = sys.argv[1], sys.argv[2], sys.argv[3]
    command = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []

    with open(request_path) as f:
        req = json.load(f)

    started_at = os.environ.get("MANIFEST_STARTED_AT", "")
    completed_at_raw = os.environ.get("MANIFEST_COMPLETED_AT", "")
    completed_at = completed_at_raw if completed_at_raw else None
    exit_status = int(os.environ.get("MANIFEST_EXIT_STATUS", "1"))
    opp_exit_status = int(os.environ.get("MANIFEST_OPP_EXIT_STATUS", "1"))

    if exit_status == 0:
        sim_status = "completed"
    elif opp_exit_status != 0:
        sim_status = "failed"
    else:
        sim_status = "incomplete"

    ini_file = req["simulation"]["ini_file"]
    sim_dir = os.path.dirname(ini_file)

    maneuvers = sim_dir == "omnetpp/simulations/platoon_maneuvers"
    road = "highway" if maneuvers else "freeway"
    input_files = [
        ini_file,
        "veins/configurations/config.xml",
        f"sumo/configurations/{road}.sumo.cfg",
        f"sumo/configurations/{road}.gui.xml",
        f"sumo/networks/{road}.net.xml",
        f"sumo/routes/{road}.rou.xml",
    ]
    baseline_ini = "omnetpp/simulations/baseline_cacc/omnetpp.ini"
    if not maneuvers and ini_file != baseline_ini and os.path.isfile(os.path.join(repo_root, baseline_ini)):
        input_files.append(baseline_ini)
    ned = "omnetpp/ned/Grad.ned" if maneuvers else "omnetpp/ned/Platooning.ned"
    if os.path.isfile(os.path.join(repo_root, ned)):
        input_files.append(ned)
    inputs_sha256 = {}
    for p in input_files:
        fp = os.path.join(repo_root, p)
        inputs_sha256[p] = sha256_file(fp) if os.path.isfile(fp) else None

    sp = git("status", "--porcelain", repo_root=repo_root)
    artifacts = discover_artifacts(output_dir, opp_exit_status)
    warnings = []
    errors = []

    evidence = req.get("evidence", {})
    present_types = {a["artifact_type"] for a in artifacts if a["status"] == "complete"}

    for ra in evidence.get("required_artifact_types", []):
        if ra != "simulation_manifest" and ra not in present_types:
            target = errors if exit_status != 0 else warnings
            target.append(f"required artifact type '{ra}' not found")

    for tg in evidence.get("required_telemetry_groups", []):
        csv_path = os.path.join(output_dir, f"telemetry_{tg}.csv")
        if not os.path.isfile(csv_path) or os.path.getsize(csv_path) == 0:
            errors.append(f"required telemetry group '{tg}' not produced or empty")

    for tg in evidence.get("optional_telemetry_groups", []):
        csv_path = os.path.join(output_dir, f"telemetry_{tg}.csv")
        if not os.path.isfile(csv_path) or os.path.getsize(csv_path) == 0:
            warnings.append(f"optional telemetry group '{tg}' not produced or empty")

    manifest = {
        "contract_version": req.get("contract_version", "1.0.0"),
        "run_id": req["run_id"],
        "scenario_id": req["scenario_id"],
        "simulation_status": sim_status,
        "started_at": started_at,
        "completed_at": completed_at,
        "seed": req["seed"],
        "simulation_environment": {
            "git_commit": git("rev-parse", "HEAD", repo_root=repo_root),
            "git_dirty": None if sp is None else bool(sp),
            "toolchain": {
                "sumo": tool_version(["sumo", "--version"], r"Version (\d[\d.]*)"),
                "omnetpp": tool_version(["opp_run", "-v"], r"^Version: (\d[\d.]*),"),
                "veins": script_version("VEINS_HOME", "/opt/veins-5.3.1", "print-veins-version"),
                "plexe": script_version("PLEXE_HOME", "/opt/plexe-3.2", "print-plexe-version"),
            },
        },
        "configuration": {
            "ini_file": ini_file,
            "config_name": req["simulation"]["config_name"],
            "simulation_dir": sim_dir,
            "parameters": req["simulation"].get("parameters", {}),
            "seed_semantics": "seed-set = ${repetition}; SUMO --seed = ${repetition} (from omnetpp.ini)",
            "command": command,
            "inputs_sha256": inputs_sha256,
        },
        "artifacts": artifacts,
        "warnings": warnings,
        "errors": errors,
    }

    with open(os.path.join(output_dir, "run_manifest.json"), "w") as f:
        json.dump(manifest, f, indent=2)
        f.write("\n")


if __name__ == "__main__":
    main()
