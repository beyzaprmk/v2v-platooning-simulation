#!/usr/bin/env python3
"""Unit tests for MSC-IC-001 telemetry extraction and bash array handling."""
import csv
import io
import os
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts", "lib"))

import extract_telemetry


class TestVecToColumnMapping(unittest.TestCase):
    """Validate vehicle_state vector-to-column mappings match the Manager contract."""

    def test_vehicle_state_columns(self):
        cols = extract_telemetry.columns_for_group("vehicle_state")
        self.assertEqual(cols, ("x", "y", "speed", "acceleration", "lane", "actual_gap"))

    def test_vehicle_state_header_matches_contract(self):
        base = list(extract_telemetry.BASE_COLUMNS)
        group = list(extract_telemetry.columns_for_group("vehicle_state"))
        header = base + group
        expected = ["run_id", "simulation_time", "vehicle_id",
                    "x", "y", "speed", "acceleration", "lane", "actual_gap"]
        self.assertEqual(header, expected)

    def test_vehicle_state_vec_mapping(self):
        m = extract_telemetry.vec_mapping_for_group("vehicle_state")
        self.assertEqual(m["posx"], "x")
        self.assertEqual(m["posy"], "y")
        self.assertEqual(m["speed"], "speed")
        self.assertEqual(m["acceleration"], "acceleration")
        self.assertEqual(m["distance"], "actual_gap")
        self.assertNotIn("relativeSpeed", m)
        self.assertNotIn("lane", m)

    def test_unknown_group_returns_empty(self):
        self.assertEqual(extract_telemetry.columns_for_group("nonexistent"), ())
        self.assertEqual(extract_telemetry.vec_mapping_for_group("nonexistent"), {})


class TestLaneMissing(unittest.TestCase):
    """Verify lane column is present but empty when no source exists."""

    def test_lane_not_in_vec_mapping(self):
        m = extract_telemetry.vec_mapping_for_group("vehicle_state")
        for vec_name in m:
            self.assertNotEqual(m[vec_name], "lane")

    def test_lane_in_group_columns(self):
        cols = extract_telemetry.columns_for_group("vehicle_state")
        self.assertIn("lane", cols)

    def test_lane_empty_in_csv(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            vec_content = (
                "version 3\n"
                "run Test-0\n"
                "vector 0 Platooning.node[0].appl speed ETV\n"
                "0\t1\t1.0\t25.5\n"
            )
            vec_path = os.path.join(tmpdir, "test.vec")
            with open(vec_path, "w") as f:
                f.write(vec_content)

            old_argv = sys.argv
            old_stderr = sys.stderr
            sys.stderr = io.StringIO()
            try:
                sys.argv = ["extract_telemetry.py", tmpdir, "RUN-1", "SCN-001", "vehicle_state"]
                extract_telemetry.main()
            finally:
                sys.stderr = old_stderr
                sys.argv = old_argv

            csv_path = os.path.join(tmpdir, "telemetry_vehicle_state.csv")
            self.assertTrue(os.path.isfile(csv_path))
            with open(csv_path) as f:
                reader = csv.DictReader(f)
                for row in reader:
                    self.assertEqual(row["lane"], "")


class TestVehicleIdExtraction(unittest.TestCase):

    def test_appl_module(self):
        self.assertEqual(extract_telemetry.extract_vehicle_id("Platooning.node[3].appl"), 3)

    def test_manager_module_returns_none(self):
        self.assertIsNone(extract_telemetry.extract_vehicle_id("Platooning.manager"))

    def test_manager_vectors_filtered_out(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            vec_content = (
                "version 3\n"
                "run Test-0\n"
                "vector 0 Platooning.manager speed ETV\n"
                "vector 1 Platooning.node[0].appl speed ETV\n"
                "0\t1\t1.0\t10.0\n"
                "1\t2\t1.0\t25.5\n"
            )
            vec_path = os.path.join(tmpdir, "test.vec")
            with open(vec_path, "w") as f:
                f.write(vec_content)

            old_argv = sys.argv
            old_stderr = sys.stderr
            sys.stderr = io.StringIO()
            try:
                sys.argv = ["extract_telemetry.py", tmpdir, "RUN-1", "SCN-001", "vehicle_state"]
                extract_telemetry.main()
            finally:
                sys.stderr = old_stderr
                sys.argv = old_argv

            csv_path = os.path.join(tmpdir, "telemetry_vehicle_state.csv")
            self.assertTrue(os.path.isfile(csv_path))
            with open(csv_path) as f:
                reader = csv.DictReader(f)
                rows = list(reader)
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["vehicle_id"], "0")
            self.assertEqual(float(rows[0]["speed"]), 25.5)


class TestExtractTelemetryEndToEnd(unittest.TestCase):
    """End-to-end extraction from a synthetic .vec file."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        vec_lines = [
            "version 3",
            "run TestRun-0",
            "vector 0 Platooning.node[0].appl posx ETV",
            "vector 1 Platooning.node[0].appl posy ETV",
            "vector 2 Platooning.node[0].appl speed ETV",
            "vector 3 Platooning.node[0].appl acceleration ETV",
            "vector 4 Platooning.node[0].appl distance ETV",
            "vector 5 Platooning.node[1].appl speed ETV",
            "0\t1\t1.0\t100.0",
            "1\t2\t1.0\t50.0",
            "2\t3\t1.0\t27.78",
            "3\t4\t1.0\t0.5",
            "4\t5\t1.0\t8.3",
            "5\t6\t1.0\t26.5",
        ]
        vec_path = os.path.join(self.tmpdir, "test.vec")
        with open(vec_path, "w") as f:
            f.write("\n".join(vec_lines) + "\n")

    def tearDown(self):
        import shutil
        shutil.rmtree(self.tmpdir)

    def _run_extract(self, groups):
        old_argv = sys.argv
        old_stderr = sys.stderr
        sys.stderr = io.StringIO()
        try:
            sys.argv = ["extract_telemetry.py", self.tmpdir, "RUN-TEST", "SCN-001"] + groups
            extract_telemetry.main()
            stderr_output = sys.stderr.getvalue()
        finally:
            sys.stderr = old_stderr
            sys.argv = old_argv
        return stderr_output

    def test_vehicle_state_csv_generated(self):
        self._run_extract(["vehicle_state"])
        csv_path = os.path.join(self.tmpdir, "telemetry_vehicle_state.csv")
        self.assertTrue(os.path.isfile(csv_path))

    def test_vehicle_state_header(self):
        self._run_extract(["vehicle_state"])
        csv_path = os.path.join(self.tmpdir, "telemetry_vehicle_state.csv")
        with open(csv_path) as f:
            reader = csv.reader(f)
            header = next(reader)
        expected = ["run_id", "simulation_time", "vehicle_id",
                    "x", "y", "speed", "acceleration", "lane", "actual_gap"]
        self.assertEqual(header, expected)

    def test_vehicle_state_data_values(self):
        self._run_extract(["vehicle_state"])
        csv_path = os.path.join(self.tmpdir, "telemetry_vehicle_state.csv")
        with open(csv_path) as f:
            reader = csv.DictReader(f)
            rows = list(reader)
        v0_rows = [r for r in rows if r["vehicle_id"] == "0"]
        self.assertEqual(len(v0_rows), 1)
        r = v0_rows[0]
        self.assertEqual(r["run_id"], "RUN-TEST")
        self.assertAlmostEqual(float(r["x"]), 100.0)
        self.assertAlmostEqual(float(r["y"]), 50.0)
        self.assertAlmostEqual(float(r["speed"]), 27.78)
        self.assertAlmostEqual(float(r["acceleration"]), 0.5)
        self.assertAlmostEqual(float(r["actual_gap"]), 8.3)
        self.assertEqual(r["lane"], "")

    def test_no_fabricated_data(self):
        self._run_extract(["vehicle_state"])
        csv_path = os.path.join(self.tmpdir, "telemetry_vehicle_state.csv")
        with open(csv_path) as f:
            reader = csv.DictReader(f)
            rows = list(reader)
        v1_rows = [r for r in rows if r["vehicle_id"] == "1"]
        self.assertEqual(len(v1_rows), 1)
        r = v1_rows[0]
        self.assertAlmostEqual(float(r["speed"]), 26.5)
        self.assertEqual(r["x"], "")
        self.assertEqual(r["y"], "")
        self.assertEqual(r["acceleration"], "")
        self.assertEqual(r["actual_gap"], "")

    def test_unknown_group_warning(self):
        stderr = self._run_extract(["nonexistent_group"])
        self.assertIn("unknown telemetry group 'nonexistent_group'", stderr)
        csv_path = os.path.join(self.tmpdir, "telemetry_nonexistent_group.csv")
        self.assertFalse(os.path.exists(csv_path))

    def test_empty_group_list_no_output(self):
        self._run_extract([])
        csvs = [f for f in os.listdir(self.tmpdir) if f.endswith(".csv")]
        self.assertEqual(csvs, [])


class TestEmptyVecFile(unittest.TestCase):
    """Extraction from a .vec file with declarations but no data samples."""

    def test_no_data_produces_no_csv(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            vec_content = (
                "version 3\n"
                "run Test-0\n"
                "vector 0 Platooning.node[0].appl speed ETV\n"
            )
            with open(os.path.join(tmpdir, "test.vec"), "w") as f:
                f.write(vec_content)
            old_argv = sys.argv
            old_stderr = sys.stderr
            sys.stderr = io.StringIO()
            try:
                sys.argv = ["extract_telemetry.py", tmpdir, "R", "S", "vehicle_state"]
                extract_telemetry.main()
                stderr_out = sys.stderr.getvalue()
            finally:
                sys.stderr = old_stderr
                sys.argv = old_argv
            self.assertIn("no data for group", stderr_out)
            self.assertFalse(os.path.isfile(os.path.join(tmpdir, "telemetry_vehicle_state.csv")))


class TestBashArrayHandling(unittest.TestCase):
    """Verify run.sh array construction does not produce empty-string arguments."""

    def _run_bash_snippet(self, script):
        result = subprocess.run(
            ["bash", "-c", script],
            capture_output=True, text=True, timeout=10,
        )
        return result

    def test_empty_required_nonempty_optional(self):
        script = '''
set -euo pipefail
required_telemetry=()
optional_telemetry=("vehicle_state")
all_telemetry=()
[ "${#required_telemetry[@]}" -gt 0 ] && all_telemetry+=("${required_telemetry[@]}")
[ "${#optional_telemetry[@]}" -gt 0 ] && all_telemetry+=("${optional_telemetry[@]}")
printf '%s\\n' "${all_telemetry[@]}"
'''
        r = self._run_bash_snippet(script)
        self.assertEqual(r.returncode, 0)
        lines = r.stdout.strip().split("\n")
        self.assertEqual(lines, ["vehicle_state"])

    def test_both_empty(self):
        script = '''
set -euo pipefail
required_telemetry=()
optional_telemetry=()
all_telemetry=()
[ "${#required_telemetry[@]}" -gt 0 ] && all_telemetry+=("${required_telemetry[@]}")
[ "${#optional_telemetry[@]}" -gt 0 ] && all_telemetry+=("${optional_telemetry[@]}")
echo "${#all_telemetry[@]}"
'''
        r = self._run_bash_snippet(script)
        self.assertEqual(r.returncode, 0)
        self.assertEqual(r.stdout.strip(), "0")

    def test_both_populated(self):
        script = '''
set -euo pipefail
required_telemetry=("vehicle_state")
optional_telemetry=("cacc_control" "safety")
all_telemetry=()
[ "${#required_telemetry[@]}" -gt 0 ] && all_telemetry+=("${required_telemetry[@]}")
[ "${#optional_telemetry[@]}" -gt 0 ] && all_telemetry+=("${optional_telemetry[@]}")
printf '%s\\n' "${all_telemetry[@]}"
'''
        r = self._run_bash_snippet(script)
        self.assertEqual(r.returncode, 0)
        lines = r.stdout.strip().split("\n")
        self.assertEqual(lines, ["vehicle_state", "cacc_control", "safety"])

    def test_no_empty_string_elements(self):
        script = '''
set -euo pipefail
required_telemetry=()
optional_telemetry=("vehicle_state")
all_telemetry=()
[ "${#required_telemetry[@]}" -gt 0 ] && all_telemetry+=("${required_telemetry[@]}")
[ "${#optional_telemetry[@]}" -gt 0 ] && all_telemetry+=("${optional_telemetry[@]}")
for g in "${all_telemetry[@]}"; do
    [ -z "$g" ] && echo "EMPTY_ELEMENT" && exit 1
done
echo "OK"
'''
        r = self._run_bash_snippet(script)
        self.assertEqual(r.returncode, 0)
        self.assertEqual(r.stdout.strip(), "OK")


if __name__ == "__main__":
    unittest.main()
