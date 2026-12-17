"""Tests for build_system_check_baselines.py — WPILOG parsing and baseline statistics."""

import struct
import sys
import tempfile
import unittest
from pathlib import Path

# Add scripts/ to the import path so we can import from the parent directory
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import build_system_check_baselines as baselines

FIXTURE_DIR = Path(__file__).resolve().parent / "fixtures"
REAL_FIXTURE = FIXTURE_DIR / "compbot_capture_sample.wpilog"


def inner_string(value):
    data = value.encode("utf-8")
    return struct.pack("<I", len(data)) + data


def record(entry_id, payload, timestamp=0):
    entry_len = 1
    size_len = 2
    timestamp_len = 1
    len_byte = ((entry_len - 1) & 0x3) | (((size_len - 1) & 0x3) << 2) | (((timestamp_len - 1) & 0x7) << 4)
    return (
        bytes([len_byte])
        + entry_id.to_bytes(entry_len, "little")
        + len(payload).to_bytes(size_len, "little")
        + timestamp.to_bytes(timestamp_len, "little")
        + payload
    )


def write_wpilog(path, entries):
    """Writes a WPILOG v2 file for the subset of types used by system check logs.

    entries: list of (name, type, value) where type is double/string/boolean.
    """
    chunks = [b"WPILOG" + struct.pack("<HI", 0x0100, 0)]
    next_id = 1
    for name, entry_type, value in entries:
        start_payload = (
            bytes([0])
            + struct.pack("<I", next_id)
            + inner_string(name)
            + inner_string(entry_type)
            + inner_string("")
        )
        chunks.append(record(0, start_payload))
        if entry_type == "double":
            payload = struct.pack("<d", value)
        elif entry_type == "string":
            payload = value.encode("utf-8")
        elif entry_type == "boolean":
            payload = bytes([1 if value else 0])
        else:
            raise ValueError(f"Unsupported fixture type: {entry_type}")
        chunks.append(record(next_id, payload))
        next_id += 1
    Path(path).write_bytes(b"".join(chunks))


def capture_log(path, robot_type="COMPBOT", mode="CAPTURE", completed=True, metrics=None):
    entries = [
        ("RealMetadata/RobotType", "string", robot_type),
        ("SystemCheck/RobotType", "string", robot_type),
        ("SystemCheck/Mode", "string", mode),
        ("SystemCheck/Overall/Completed", "boolean", False),
    ]
    for (step, metric), value in (metrics or {}).items():
        entries.append(
            (f"SystemCheck/Steps/{step}/Metrics/{metric}/Value", "double", value)
        )
    entries.append(("SystemCheck/Overall/Completed", "boolean", completed))
    write_wpilog(path, entries)


class TestWPILogReader(unittest.TestCase):
    def test_parses_real_wpilog_fixture(self):
        values = baselines.read_wpilog(REAL_FIXTURE)
        self.assertEqual(values["SystemCheck/Mode"], "CAPTURE")
        self.assertEqual(values["RealMetadata/RobotType"], "COMPBOT")
        self.assertIs(values["SystemCheck/Overall/Completed"], True)
        self.assertAlmostEqual(
            values["SystemCheck/Steps/FlywheelSpinup/Metrics/VelocityMotor0Rpm/Value"],
            2125.25,
        )
        self.assertAlmostEqual(
            values["SystemCheck/Steps/FlywheelSpinup/Metrics/StatorCurrentMotor0Amps/Value"],
            12.5,
        )
        self.assertAlmostEqual(
            values["SystemCheck/Steps/HoodUp/Metrics/PositionDegrees/Value"], 40.25
        )

    def test_extracts_capture_run_from_real_fixture(self):
        run = baselines.extract_capture_run(REAL_FIXTURE)
        self.assertIsNotNone(run)
        self.assertEqual(run["robot_type"], "COMPBOT")
        self.assertAlmostEqual(
            run["metrics"]["FlywheelSpinup"]["VelocityMotor0Rpm"], 2125.25
        )
        self.assertAlmostEqual(run["metrics"]["HoodUp"]["PositionDegrees"], 40.25)

    def test_parses_synthetic_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.wpilog"
            capture_log(
                path,
                metrics={("FlywheelSpinup", "VelocityMotor0Rpm"): 2100.0},
            )
            values = baselines.read_wpilog(path)
            self.assertEqual(values["SystemCheck/RobotType"], "COMPBOT")
            self.assertAlmostEqual(
                values["SystemCheck/Steps/FlywheelSpinup/Metrics/VelocityMotor0Rpm/Value"],
                2100.0,
            )

    def test_rejects_unknown_mode_and_incomplete_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            check_log = Path(tmp) / "check.wpilog"
            capture_log(
                check_log,
                mode="CHECK",
                metrics={("Step", "Metric"): 1.0},
            )
            self.assertIsNone(baselines.extract_capture_run(check_log))

            incomplete_log = Path(tmp) / "incomplete.wpilog"
            capture_log(
                incomplete_log,
                completed=False,
                metrics={("Step", "Metric"): 1.0},
            )
            self.assertIsNone(baselines.extract_capture_run(incomplete_log))


class TestBaselineStatistics(unittest.TestCase):
    def test_builds_bounds_from_multiple_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            velocities = [2000.0, 2050.0, 2100.0, 2150.0, 2200.0]
            currents = [8.0, 9.0, 10.0, 11.0, 12.0]
            for index, (velocity, current) in enumerate(zip(velocities, currents)):
                path = Path(tmp) / f"run_{index}.wpilog"
                capture_log(
                    path,
                    metrics={
                        ("FlywheelSpinup", "VelocityMotor0Rpm"): velocity,
                        ("FlywheelSpinup", "StatorCurrentMotor0Amps"): current,
                    },
                )
                logs.append(path)

            result, sources = baselines.build_baselines(logs, min_runs=5)

            self.assertIn("COMPBOT", result)
            velocity = result["COMPBOT"]["FlywheelSpinup"]["VelocityMotor0Rpm"]
            # range 200, margin max(0.25 * 200, 50) = 50
            self.assertAlmostEqual(velocity["min"], 1950.0)
            self.assertAlmostEqual(velocity["max"], 2250.0)
            current = result["COMPBOT"]["FlywheelSpinup"]["StatorCurrentMotor0Amps"]
            # range 4, margin max(0.25 * 4, 1.0) = 1.0
            self.assertAlmostEqual(current["min"], 7.0)
            self.assertAlmostEqual(current["max"], 13.0)
            self.assertEqual(len(sources["COMPBOT"]), 5)

    def test_skips_when_fewer_than_min_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            for index in range(3):
                path = Path(tmp) / f"run_{index}.wpilog"
                capture_log(
                    path,
                    metrics={("FlywheelSpinup", "VelocityMotor0Rpm"): 2000.0 + index},
                )
                logs.append(path)

            result, _ = baselines.build_baselines(logs, min_runs=5)

            self.assertEqual(result, {})

    def test_trims_outlier_runs(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            values = [100.0, 101.0, 102.0, 103.0, 104.0, 1000.0]
            for index, value in enumerate(values):
                path = Path(tmp) / f"run_{index}.wpilog"
                capture_log(
                    path,
                    metrics={("HoodUp", "PositionDegrees"): value},
                )
                logs.append(path)

            result, _ = baselines.build_baselines(logs, min_runs=5)

            position = result["COMPBOT"]["HoodUp"]["PositionDegrees"]
            self.assertEqual(position["runs_used"], 5)
            self.assertEqual(position["runs_removed"], 1)
            self.assertLess(position["max"], 200.0)

    def test_percentile_bounds_used_for_many_runs(self):
        values = [float(value) for value in range(1, 11)]
        bounds = baselines.compute_bounds(
            values,
            "Value",
            min_runs=5,
            margin_fraction=0.25,
            percentile_min_runs=10,
        )
        # p5 = 1.45, p95 = 9.55, range = 8.1, margin = 2.025
        self.assertAlmostEqual(bounds["min"], 1.45 - 2.025)
        self.assertAlmostEqual(bounds["max"], 9.55 + 2.025)

    def test_robot_type_filter(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            for index in range(5):
                comp = Path(tmp) / f"comp_{index}.wpilog"
                capture_log(
                    comp,
                    robot_type="COMPBOT",
                    metrics={("Step", "VelocityRpm"): 1000.0 + index},
                )
                wood = Path(tmp) / f"wood_{index}.wpilog"
                capture_log(
                    wood,
                    robot_type="WOODBOT",
                    metrics={("Step", "VelocityRpm"): 500.0 + index},
                )
                logs.extend([comp, wood])

            result, sources = baselines.build_baselines(
                logs, min_runs=5, robot_type_filter="WOODBOT"
            )

            self.assertEqual(set(result.keys()), {"WOODBOT"})
            self.assertEqual(set(sources.keys()), {"WOODBOT"})

    def test_margin_floors_by_unit_suffix(self):
        self.assertEqual(baselines.absolute_margin_floor("VelocityMotor0Rpm"), 50.0)
        self.assertEqual(baselines.absolute_margin_floor("StatorCurrentAmps"), 1.0)
        self.assertEqual(baselines.absolute_margin_floor("PositionDegrees"), 1.0)
        self.assertEqual(baselines.absolute_margin_floor("DistanceMeters"), 0.02)
        self.assertEqual(baselines.absolute_margin_floor("UnknownMetric"), 0.1)

    def test_renders_java_with_baseline_entries(self):
        bounds = {
            "min": 900.0,
            "max": 1100.0,
            "runs_used": 5,
            "runs_removed": 0,
            "observed_min": 950.0,
            "observed_max": 1050.0,
            "margin": 50.0,
        }
        java = baselines.render_java(
            {"COMPBOT": {"StepA": {"VelocityRpm": bounds}}},
            {"COMPBOT": ["log_a.wpilog"]},
        )
        self.assertIn("package frc.robot.SystemCheck;", java)
        self.assertIn('"StepA"', java)
        self.assertIn('"VelocityRpm", new MetricBaseline(900.0000, 1100.0000)', java)
        self.assertIn("log_a.wpilog", java)
        self.assertIn("public static MetricBaseline get(", java)

    def test_empty_logs_generate_empty_baselines(self):
        result, sources = baselines.build_baselines([])
        self.assertEqual(result, {})
        self.assertEqual(sources, {})


if __name__ == "__main__":
    unittest.main()
