#!/usr/bin/env python3
"""Validate an MSC-IC-001 execution request and emit shell-safe key=value lines.

Usage: parse_request.py <request.json> <repo_root>

Exit 0 and print key=value lines on success; exit 1 with an error message on
stderr otherwise.  Values are read line by line with IFS='=' read -r key value
in the calling shell — no eval, no quoting issues for simple values.
"""
import json
import os
import re
import sys
from pathlib import Path

SUPPORTED_CONTRACT_ID = "MSC-IC-001"
SUPPORTED_VERSION_MAJOR = 1

SEMVER_RE = re.compile(r"^\d+\.\d+\.\d+$")
ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
CONFIG_SECTION_RE = re.compile(r"^\s*\[\s*Config\s+([^\]]+?)\s*\]\s*(?:#.*)?$")
INCLUDE_RE = re.compile(r"^\s*include\s+(.+?)\s*(?:#.*)?$")

VALID_EXECUTION_MODES = ("headless", "x11", "novnc")


def die(msg):
    print(f"parse_request: error: {msg}", file=sys.stderr)
    sys.exit(1)


def validate_path_safety(path, label):
    if os.path.isabs(path):
        die(f"{label} must be a relative path, got '{path}'")
    normalized = os.path.normpath(path)
    parts = normalized.split(os.sep)
    if ".." in parts:
        die(f"{label} contains path traversal: '{path}'")
    return normalized


def collect_ini_configs(ini_path, repo_root, visited=None):
    """Recursively collect [Config <name>] sections from an INI file and its includes."""
    if visited is None:
        visited = set()
    resolved = Path(ini_path).resolve()
    if resolved in visited or not resolved.is_file():
        return set()
    try:
        resolved.relative_to(Path(repo_root).resolve())
    except ValueError:
        return set()
    visited.add(resolved)
    configs = set()
    try:
        text = resolved.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return configs
    for line in text.splitlines():
        m_cfg = CONFIG_SECTION_RE.match(line)
        if m_cfg:
            configs.add(m_cfg.group(1).strip())
            continue
        m_inc = INCLUDE_RE.match(line)
        if m_inc:
            inc_rel = m_inc.group(1).strip().strip('"').strip("'")
            configs.update(collect_ini_configs(resolved.parent / inc_rel, repo_root, visited))
    return configs


def main():
    if len(sys.argv) != 3:
        die("usage: parse_request.py <request.json> <repo_root>")

    request_path = sys.argv[1]
    repo_root = sys.argv[2]

    # --- JSON syntax ---
    try:
        with open(request_path) as f:
            req = json.load(f)
    except json.JSONDecodeError as e:
        die(f"invalid JSON: {e}")
    except OSError as e:
        die(f"cannot read request file: {e}")

    if not isinstance(req, dict):
        die("request must be a JSON object")

    # --- Contract ID and version ---
    cid = req.get("contract_id")
    if cid != SUPPORTED_CONTRACT_ID:
        die(f"unsupported contract_id '{cid}', expected '{SUPPORTED_CONTRACT_ID}'")

    cv = req.get("contract_version", "")
    if not isinstance(cv, str) or not SEMVER_RE.match(cv):
        die(f"contract_version must be semver, got '{cv}'")
    major = int(cv.split(".")[0])
    if major != SUPPORTED_VERSION_MAJOR:
        die(f"unsupported contract_version '{cv}' (supported major: {SUPPORTED_VERSION_MAJOR})")

    # --- Required scalar fields ---
    for field in ("run_id", "scenario_id"):
        val = req.get(field)
        if not isinstance(val, str) or not val:
            die(f"'{field}' must be a non-empty string")
        if not ID_RE.match(val):
            die(f"'{field}' does not match required pattern: '{val}'")

    output_dir_val = req.get("output_dir")
    if not isinstance(output_dir_val, str) or not output_dir_val:
        die("'output_dir' must be a non-empty string")

    seed = req.get("seed")
    if not isinstance(seed, int) or isinstance(seed, bool) or seed < 0:
        die(f"'seed' must be a non-negative integer, got {seed!r}")

    execution_mode = req.get("execution_mode")
    if execution_mode not in VALID_EXECUTION_MODES:
        die(f"'execution_mode' must be one of {VALID_EXECUTION_MODES}, got '{execution_mode}'")

    # --- Simulation section ---
    sim = req.get("simulation")
    if not isinstance(sim, dict):
        die("'simulation' must be an object")

    ini_file = sim.get("ini_file")
    if not isinstance(ini_file, str) or not ini_file:
        die("'simulation.ini_file' must be a non-empty string")

    config_name = sim.get("config_name")
    if not isinstance(config_name, str) or not config_name:
        die("'simulation.config_name' must be a non-empty string")

    parameters = sim.get("parameters")
    if parameters is None:
        die("'simulation.parameters' is required")
    if not isinstance(parameters, dict):
        die("'simulation.parameters' must be an object")
    for k, v in parameters.items():
        if not isinstance(k, str):
            die(f"parameter key must be a string, got {k!r}")
        if not isinstance(v, str):
            die(f"parameter value for '{k}' must be a string, got {v!r}")

    # --- Path safety for ini_file ---
    ini_file = validate_path_safety(ini_file, "simulation.ini_file")
    repo_root_path = Path(repo_root).resolve()
    ini_abs = (repo_root_path / ini_file).resolve()
    try:
        ini_abs.relative_to(repo_root_path)
    except ValueError:
        die(f"simulation.ini_file escapes repository root: '{ini_file}'")
    if not ini_abs.is_file():
        die(f"simulation.ini_file not found: '{ini_file}' (resolved to '{ini_abs}')")

    # --- Validate config section exists in the INI file ---
    available_configs = collect_ini_configs(ini_abs, repo_root)
    if config_name not in available_configs and "General" not in available_configs:
        if available_configs:
            die(f"config '{config_name}' not found in {ini_file} (available: {sorted(available_configs)})")

    # --- Output directory ---
    output_dir = req["output_dir"]
    if not os.path.isabs(output_dir):
        die(f"'output_dir' must be an absolute path, got '{output_dir}'")
    if " " in output_dir:
        die(f"'output_dir' must not contain spaces: '{output_dir}'")

    # --- Evidence section (required by MSC-IC-001) ---
    evidence = req.get("evidence")
    if not isinstance(evidence, dict):
        die("'evidence' is required and must be an object")
    required_artifact_types = evidence.get("required_artifact_types")
    required_telemetry = evidence.get("required_telemetry_groups")
    optional_telemetry = evidence.get("optional_telemetry_groups")
    for name, lst in [("required_artifact_types", required_artifact_types),
                      ("required_telemetry_groups", required_telemetry),
                      ("optional_telemetry_groups", optional_telemetry)]:
        if not isinstance(lst, list) or not all(isinstance(x, str) for x in lst):
            die(f"'evidence.{name}' is required and must be an array of strings")

    # --- Emit shell-safe output ---
    print(f"run_id={req['run_id']}")
    print(f"scenario_id={req['scenario_id']}")
    print(f"seed={seed}")
    print(f"execution_mode={execution_mode}")
    print(f"ini_file={ini_file}")
    print(f"config_name={config_name}")
    print(f"output_dir={output_dir}")
    print(f"contract_version={cv}")
    for k, v in parameters.items():
        print(f"param:{k}={v}")
    for i, a in enumerate(required_artifact_types):
        print(f"evidence_required_artifact:{i}={a}")
    for i, t in enumerate(required_telemetry):
        print(f"evidence_required_telemetry:{i}={t}")
    for i, t in enumerate(optional_telemetry):
        print(f"evidence_optional_telemetry:{i}={t}")


if __name__ == "__main__":
    main()
