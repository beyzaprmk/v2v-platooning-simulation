#!/usr/bin/env python3
"""Extract structured measurement telemetry from OMNeT++ .vec files.

Usage:
    extract_telemetry.py <output_dir> <run_id> <scenario_id> [group1 group2 ...]

Reads all .vec files in <output_dir>, extracts vectors that belong to the
requested telemetry groups, and writes wide-format CSV per group:
    telemetry_<group>.csv

CSV format follows the MSC-IC-001 vehicle telemetry CSV contract:
    Base columns: run_id, simulation_time, vehicle_id
    Group columns: as defined in TELEMETRY_GROUPS (Manager-authoritative names)

No JSONL is produced for measurement telemetry.  The MSC-IC-001 telemetry
event schema (section 4.2) is for discrete application events (packet exchanges,
FSM transitions, safety events), which are NOT extractable from .vec
time-series data.  Producing event JSONL from vector samples would
misrepresent measurement records as application events.

If no groups are given, no files are written (no-op).  Unknown groups produce
a warning on stderr but do not cause a non-zero exit.

Telemetry groups and OMNeT++ vector to Manager column mappings:

    vehicle_state:
        speed -> speed, acceleration -> acceleration, posx -> x, posy -> y,
        distance -> actual_gap   (lane: not available from .vec)

    cacc_control:
        distance -> actual_gap, controllerAcceleration -> controller_output
        (desired_gap, speed_error, control_mode: not available)

    actuator:
        controllerAcceleration -> commanded_acceleration,
        acceleration -> actual_acceleration

    safety:
        distance -> actual_gap   (ttc: not available from .vec)

Only vectors that actually exist in the .vec file contribute columns.
Groups with no matching vectors produce no output file.
"""
import csv
import os
import re
import sys
from collections import defaultdict

TELEMETRY_GROUPS = {
    "vehicle_state": ("x", "y", "speed", "acceleration", "lane", "actual_gap"),
    "cacc_control": ("desired_gap", "actual_gap", "speed_error", "controller_output", "control_mode"),
    "actuator": ("commanded_acceleration", "actual_acceleration"),
    "safety": ("ttc", "actual_gap"),
}

BASE_COLUMNS = ("run_id", "simulation_time", "vehicle_id")

VEC_TO_COLUMN = {
    "speed": "speed",
    "acceleration": "acceleration",
    "posx": "x",
    "posy": "y",
    "distance": "actual_gap",
    "controllerAcceleration": "controller_output",
}

VEC_TO_COLUMN_ACTUATOR = {
    "controllerAcceleration": "commanded_acceleration",
    "acceleration": "actual_acceleration",
}


def columns_for_group(group_name):
    return TELEMETRY_GROUPS.get(group_name, ())


def vec_mapping_for_group(group_name):
    """Return {omnetpp_vector_name: manager_column_name} for a group."""
    group_cols = set(columns_for_group(group_name))
    if group_name == "actuator":
        return {vec: col for vec, col in VEC_TO_COLUMN_ACTUATOR.items() if col in group_cols}
    return {vec: col for vec, col in VEC_TO_COLUMN.items() if col in group_cols}


def parse_vec_file(path):
    """Parse an OMNeT++ .vec file (version 3).

    Returns:
        vectors: dict mapping vector_id -> {module, name}
        data:    list of (vector_id, sim_time, value)
    """
    vectors = {}
    data = []
    with open(path) as f:
        for line in f:
            if line.startswith("vector "):
                parts = line.split()
                if len(parts) >= 4:
                    vid = int(parts[1])
                    module = parts[2]
                    name = parts[3]
                    vectors[vid] = {"module": module, "name": name}
            elif line and line[0].isdigit():
                parts = line.split()
                if len(parts) >= 4:
                    vid = int(parts[0])
                    sim_time = float(parts[2])
                    value = float(parts[3])
                    data.append((vid, sim_time, value))
    return vectors, data


def extract_vehicle_id(module):
    """Extract numeric vehicle id from a module path like Platooning.node[3].appl."""
    m = re.search(r"node\[(\d+)\]", module)
    return int(m.group(1)) if m else None


def main():
    if len(sys.argv) < 4:
        print("usage: extract_telemetry.py <output_dir> <run_id> <scenario_id> [group ...]",
              file=sys.stderr)
        sys.exit(1)

    output_dir = sys.argv[1]
    run_id = sys.argv[2]
    scenario_id = sys.argv[3]
    requested_groups = sys.argv[4:] if len(sys.argv) > 4 else []

    if not requested_groups:
        return

    vec_files = sorted(
        os.path.join(output_dir, f)
        for f in os.listdir(output_dir)
        if f.endswith(".vec") and os.path.isfile(os.path.join(output_dir, f))
    )
    if not vec_files:
        print("extract_telemetry: warning: no .vec files in output directory", file=sys.stderr)
        return

    all_vectors = {}
    all_data = []
    for vf in vec_files:
        vectors, data = parse_vec_file(vf)
        for vid, info in vectors.items():
            all_vectors[vid] = info
        all_data.extend(data)

    for group_name in requested_groups:
        if group_name not in TELEMETRY_GROUPS:
            print(f"extract_telemetry: warning: unknown telemetry group '{group_name}'",
                  file=sys.stderr)
            continue

        group_cols = columns_for_group(group_name)
        vec_map = vec_mapping_for_group(group_name)

        matching_vids = {}
        for vid, info in all_vectors.items():
            if info["name"] in vec_map:
                matching_vids[vid] = vec_map[info["name"]]

        if not matching_vids:
            print(f"extract_telemetry: warning: no vectors for group '{group_name}'",
                  file=sys.stderr)
            continue

        samples = defaultdict(dict)
        for vid, sim_time, value in all_data:
            if vid not in matching_vids:
                continue
            info = all_vectors[vid]
            vehicle_id = extract_vehicle_id(info["module"])
            if vehicle_id is None:
                continue
            col_name = matching_vids[vid]
            key = (sim_time, vehicle_id)
            samples[key][col_name] = value

        if not samples:
            print(f"extract_telemetry: warning: no data for group '{group_name}'",
                  file=sys.stderr)
            continue

        csv_path = os.path.join(output_dir, f"telemetry_{group_name}.csv")
        header = list(BASE_COLUMNS) + list(group_cols)

        sorted_keys = sorted(samples.keys(), key=lambda k: (k[0], k[1] or 0))

        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            for key in sorted_keys:
                sim_time, vehicle_id = key
                row = [run_id, sim_time, vehicle_id if vehicle_id is not None else ""]
                col_data = samples[key]
                for col in group_cols:
                    row.append(col_data.get(col, ""))
                writer.writerow(row)

        num_rows = len(sorted_keys)
        populated = [c for c in group_cols if any(c in samples[k] for k in samples)]
        missing = [c for c in group_cols if c not in populated]
        print(f"extract_telemetry: {group_name}: {num_rows} rows -> {os.path.basename(csv_path)}"
              f" (columns populated: {populated or 'none'}"
              f"{'; not available: ' + str(missing) if missing else ''})",
              file=sys.stderr)


if __name__ == "__main__":
    main()
