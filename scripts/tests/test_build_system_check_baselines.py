"""Tests for build_system_check_baselines.py — WPILOG parsing and baseline statistics."""

import contextlib
import io
import shutil
import struct
import subprocess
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


def multi_run_log(path, runs):
    """Writes one WPILOG containing several system check runs in order.

    runs: list of dicts with keys mode, completed, metrics and optional robot_type.
    """
    entries = [("RealMetadata/RobotType", "string", "COMPBOT")]
    for run in runs:
        entries.append(("SystemCheck/RobotType", "string", run.get("robot_type", "COMPBOT")))
        entries.append(("SystemCheck/Mode", "string", run["mode"]))
        entries.append(("SystemCheck/Overall/Completed", "boolean", False))
        for (step, metric), value in run.get("metrics", {}).items():
            entries.append(
                (f"SystemCheck/Steps/{step}/Metrics/{metric}/Value", "double", value)
            )
        entries.append(
            ("SystemCheck/Overall/Completed", "boolean", run.get("completed", True))
        )
    write_wpilog(path, entries)


def advantagekit_capture_log(
    path, robot_type="COMPBOT", mode="CAPTURE", completed=True, metrics=None
):
    """Writes a capture log using the entry names AdvantageKit actually produces.

    AdvantageKit's LogTable root prefix is "/", so outputs are written under
    "/RealOutputs/" and metadata under "/RealMetadata/".
    """
    entries = [
        ("/RealMetadata/RobotType", "string", robot_type),
        ("/RealOutputs/SystemCheck/RobotType", "string", robot_type),
        ("/RealOutputs/SystemCheck/Mode", "string", mode),
        ("/RealOutputs/SystemCheck/Overall/Completed", "boolean", False),
        ("/RealOutputs/Robot/LoopTiming/Overrun", "boolean", False),
    ]
    for (step, metric), value in (metrics or {}).items():
        entries.append(
            (
                f"/RealOutputs/SystemCheck/Steps/{step}/Metrics/{metric}/Value",
                "double",
                value,
            )
        )
    entries.append(("/RealOutputs/SystemCheck/Overall/Completed", "boolean", completed))
    write_wpilog(path, entries)


def compile_java(java_source, work_dir):
    """Compiles generated SystemCheckBaselines.java against minimal stubs.

    Returns (returncode, stderr). Raises unittest.SkipTest when no JDK is available.
    """
    javac = shutil.which("javac")
    if javac is None:
        raise unittest.SkipTest("javac not available")
    source_root = Path(work_dir) / "src"
    package_dir = source_root / "frc" / "robot" / "SystemCheck"
    package_dir.mkdir(parents=True, exist_ok=True)
    (package_dir / "SystemCheckBaselines.java").write_text(java_source, encoding="utf-8")
    (package_dir / "MetricBaseline.java").write_text(
        "package frc.robot.SystemCheck;\n"
        "public record MetricBaseline(double min, double max) {}\n",
        encoding="utf-8",
    )
    (source_root / "frc" / "robot" / "Constants.java").write_text(
        "package frc.robot;\n"
        "public class Constants {\n"
        "  public enum RobotType { SIM, WOODBOT, COMPBOT, PRACTICEBOT, REPLAY }\n"
        "}\n",
        encoding="utf-8",
    )
    sources = sorted(str(path) for path in source_root.rglob("*.java"))
    result = subprocess.run(
        [javac, "-d", str(Path(work_dir) / "classes"), *sources],
        capture_output=True,
        text=True,
    )
    return result.returncode, result.stderr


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

    def test_uses_last_completed_capture_run_in_multi_run_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture_then_check.wpilog"
            multi_run_log(
                path,
                [
                    {
                        "mode": "CAPTURE",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 40.25},
                    },
                    {
                        "mode": "CHECK",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 12.0},
                    },
                ],
            )
            run = baselines.extract_capture_run(path)
            self.assertIsNotNone(run)
            self.assertAlmostEqual(run["metrics"]["HoodUp"]["PositionDegrees"], 40.25)

    def test_ignores_incomplete_later_capture_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture_then_interrupted.wpilog"
            multi_run_log(
                path,
                [
                    {
                        "mode": "CAPTURE",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 40.25},
                    },
                    {
                        "mode": "CAPTURE",
                        "completed": False,
                        "metrics": {("HoodUp", "PositionDegrees"): 99.0},
                    },
                ],
            )
            run = baselines.extract_capture_run(path)
            self.assertIsNotNone(run)
            self.assertAlmostEqual(run["metrics"]["HoodUp"]["PositionDegrees"], 40.25)

    def test_extracts_every_completed_capture_run_from_one_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "many_captures.wpilog"
            multi_run_log(
                path,
                [
                    {
                        "mode": "CAPTURE",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 40.25},
                    },
                    {
                        "mode": "CAPTURE",
                        "completed": False,
                        "metrics": {("HoodUp", "PositionDegrees"): 99.0},
                    },
                    {
                        "mode": "CHECK",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 12.0},
                    },
                    {
                        "mode": "CAPTURE",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 41.5},
                    },
                ],
            )
            runs = baselines.extract_capture_runs(path)

            self.assertEqual(len(runs), 2)
            self.assertAlmostEqual(runs[0]["metrics"]["HoodUp"]["PositionDegrees"], 40.25)
            self.assertAlmostEqual(runs[1]["metrics"]["HoodUp"]["PositionDegrees"], 41.5)

    def test_baseline_uses_all_capture_runs_in_one_log(self):
        """Five capture runs inside a single log are five samples, not one."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "one_boot.wpilog"
            multi_run_log(
                path,
                [
                    {
                        "mode": "CAPTURE",
                        "completed": True,
                        "metrics": {("HoodUp", "PositionDegrees"): 40.0 + index},
                    }
                    for index in range(5)
                ],
            )

            result, sources = baselines.build_baselines([path], min_runs=5)

            position = result["COMPBOT"]["HoodUp"]["PositionDegrees"]
            self.assertEqual(position["runs_used"], 5)
            self.assertEqual(len(sources["COMPBOT"]), 5)

    def test_parses_advantagekit_prefixed_log(self):
        """Real AdvantageKit logs prefix every entry with /RealOutputs/ or /RealMetadata/."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "akit_log.wpilog"
            advantagekit_capture_log(
                path,
                metrics={
                    ("HoodUp", "PositionDegrees"): 40.25,
                    ("FlywheelSpinup", "VelocityMotor0Rpm"): 2125.25,
                },
            )
            values = baselines.read_wpilog(path)
            self.assertEqual(values["SystemCheck/Mode"], "CAPTURE")
            self.assertEqual(values["RealMetadata/RobotType"], "COMPBOT")
            self.assertIs(values["SystemCheck/Overall/Completed"], True)
            self.assertAlmostEqual(
                values["SystemCheck/Steps/HoodUp/Metrics/PositionDegrees/Value"], 40.25
            )

            run = baselines.extract_capture_run(path)
            self.assertIsNotNone(run)
            self.assertEqual(run["robot_type"], "COMPBOT")
            self.assertAlmostEqual(
                run["metrics"]["FlywheelSpinup"]["VelocityMotor0Rpm"], 2125.25
            )

    def test_ignores_replay_tables(self):
        """Replay logs (ReplayOutputs) must not be mistaken for robot capture runs."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "replay.wpilog"
            entries = [
                ("/ReplayMetadata/RobotType", "string", "COMPBOT"),
                ("/ReplayOutputs/SystemCheck/RobotType", "string", "COMPBOT"),
                ("/ReplayOutputs/SystemCheck/Mode", "string", "CAPTURE"),
                ("/ReplayOutputs/SystemCheck/Overall/Completed", "boolean", True),
                ("/ReplayOutputs/SystemCheck/Steps/HoodUp/Metrics/PositionDegrees/Value", "double", 40.25),
            ]
            write_wpilog(path, entries)
            self.assertIsNone(baselines.extract_capture_run(path))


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

            stderr = io.StringIO()
            with contextlib.redirect_stderr(stderr):
                result, _ = baselines.build_baselines(logs, min_runs=5)

            position = result["COMPBOT"]["HoodUp"]["PositionDegrees"]
            self.assertEqual(position["runs_used"], 5)
            self.assertEqual(position["runs_removed"], 1)
            self.assertLess(position["max"], 200.0)
            self.assertIn("trimmed 1 outlier run(s)", stderr.getvalue())

    def test_trims_gross_outlier_when_median_deviation_is_zero(self):
        kept, removed = baselines.trim_outliers([100.0, 100.0, 100.0, 100.0, 0.0])
        self.assertEqual(removed, 1)
        self.assertEqual(kept, [100.0, 100.0, 100.0, 100.0])

        unchanged_kept, unchanged_removed = baselines.trim_outliers([2.0, 2.0, 2.0])
        self.assertEqual(unchanged_removed, 0)
        self.assertEqual(unchanged_kept, [2.0, 2.0, 2.0])

    def test_keeps_non_zero_runs_when_median_and_deviation_are_zero(self):
        """A metric whose median is zero has no usable MAD scale; nothing may be trimmed."""
        kept, removed = baselines.trim_outliers([0.0, 0.0, 0.0, 0.0, 5.0])
        self.assertEqual(removed, 0)
        self.assertEqual(kept, [0.0, 0.0, 0.0, 0.0, 5.0])

    def test_bounds_cover_spread_for_zero_median_metric(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            values = [0.0, 0.0, 0.0, 0.0, 5.0]
            for index, value in enumerate(values):
                path = Path(tmp) / f"run_{index}.wpilog"
                capture_log(
                    path,
                    metrics={("FlywheelSpindown", "VelocityMotor0Rpm"): value},
                )
                logs.append(path)

            result, _ = baselines.build_baselines(logs, min_runs=5)

            velocity = result["COMPBOT"]["FlywheelSpindown"]["VelocityMotor0Rpm"]
            self.assertEqual(velocity["runs_removed"], 0)
            self.assertLessEqual(velocity["min"], 0.0)
            self.assertGreaterEqual(velocity["max"], 5.0)

    def test_report_preserves_sections_for_preserved_robot_types(self):
        bounds = {
            "min": 900.0,
            "max": 1100.0,
            "runs_used": 5,
            "runs_removed": 0,
            "observed_min": 950.0,
            "observed_max": 1050.0,
            "margin": 50.0,
        }
        previous_report = baselines.render_report(
            {"WOODBOT": {"StepA": {"VelocityRpm": bounds}}},
            {"WOODBOT": ["old_wood.wpilog"]},
            5,
            0.25,
            10,
        )
        sections = baselines.extract_report_sections(previous_report)
        self.assertIn("WOODBOT", sections)

        report = baselines.render_report(
            {"COMPBOT": {"StepB": {"VelocityRpm": bounds}}},
            {"COMPBOT": ["new_comp.wpilog"]},
            5,
            0.25,
            10,
            preserved_sections=sections,
            preserved_types=["WOODBOT"],
        )

        self.assertIn("## COMPBOT", report)
        self.assertIn("new_comp.wpilog", report)
        self.assertIn("## WOODBOT", report)
        self.assertIn("old_wood.wpilog", report)
        self.assertIn("Preserved from the previous report", report)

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

    def test_extracts_existing_robot_tables(self):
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

        tables = baselines.extract_existing_robot_tables(java)

        self.assertEqual(set(tables.keys()), set(baselines.ROBOT_TYPES))
        self.assertTrue(tables["COMPBOT"].endswith(");"))
        self.assertIn('"StepA"', tables["COMPBOT"])
        self.assertTrue(tables["PRACTICEBOT"].endswith("Map.of();"))
        self.assertEqual(baselines.extract_existing_robot_tables(""), {})

    def test_render_preserves_tables_for_robot_types_without_runs(self):
        bounds = {
            "min": 900.0,
            "max": 1100.0,
            "runs_used": 5,
            "runs_removed": 0,
            "observed_min": 950.0,
            "observed_max": 1050.0,
            "margin": 50.0,
        }
        previous = baselines.render_java(
            {
                "COMPBOT": {"StepA": {"VelocityRpm": bounds}},
                "PRACTICEBOT": {"StepA": {"VelocityRpm": bounds}},
            },
            {"COMPBOT": ["old_comp.wpilog"], "PRACTICEBOT": ["old_practice.wpilog"]},
        )
        preserved = baselines.extract_existing_robot_tables(previous)

        java = baselines.render_java(
            {"COMPBOT": {"StepA": {"VelocityRpm": bounds}}},
            {"COMPBOT": ["log_a.wpilog"]},
            robot_type_filter="COMPBOT",
            preserved_tables=preserved,
        )

        self.assertIn(preserved["PRACTICEBOT"], java)
        self.assertIn("PRACTICEBOT: preserved from the previous output file", java)
        # A robot type with no runs and no previous declaration stays empty.
        self.assertIn("WOODBOT = Map.of();", java)
        self.assertIn("COMPBOT =\n      Map.ofEntries(", java)

        with tempfile.TemporaryDirectory() as tmp:
            returncode, stderr = compile_java(java, tmp)
            self.assertEqual(returncode, 0, f"generated Java failed to compile:\n{stderr}")

    def test_main_preserves_existing_baselines_for_other_robot_types(self):
        bounds = {
            "min": 900.0,
            "max": 1100.0,
            "runs_used": 5,
            "runs_removed": 0,
            "observed_min": 950.0,
            "observed_max": 1050.0,
            "margin": 50.0,
        }
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "SystemCheckBaselines.java"
            report = Path(tmp) / "report.md"
            output.write_text(
                baselines.render_java(
                    {
                        "COMPBOT": {"StepA": {"VelocityRpm": bounds}},
                        "WOODBOT": {"StepA": {"VelocityRpm": bounds}},
                    },
                    {"COMPBOT": ["old_comp.wpilog"], "WOODBOT": ["old_wood.wpilog"]},
                ),
                encoding="utf-8",
            )
            report.write_text(
                baselines.render_report(
                    {
                        "COMPBOT": {"StepA": {"VelocityRpm": bounds}},
                        "WOODBOT": {"StepA": {"VelocityRpm": bounds}},
                    },
                    {"COMPBOT": ["old_comp.wpilog"], "WOODBOT": ["old_wood.wpilog"]},
                    5,
                    0.25,
                    10,
                ),
                encoding="utf-8",
            )
            wood_declaration = baselines.extract_existing_robot_tables(
                output.read_text(encoding="utf-8")
            )["WOODBOT"]

            logs = []
            for index in range(5):
                path = Path(tmp) / f"comp_{index}.wpilog"
                capture_log(
                    path,
                    robot_type="COMPBOT",
                    metrics={("Step", "VelocityRpm"): 1000.0 + index},
                )
                logs.append(str(path))

            stderr = io.StringIO()
            with contextlib.redirect_stderr(stderr):
                returncode = baselines.main(
                    logs + ["--output", str(output), "--report", str(report), "--min-runs", "5"]
                )

            self.assertEqual(returncode, 0)
            self.assertIn("WOODBOT", stderr.getvalue())
            updated = output.read_text(encoding="utf-8")
            self.assertIn(wood_declaration, updated)
            regenerated = baselines.extract_existing_robot_tables(updated)
            self.assertIn('"Step"', regenerated["COMPBOT"])
            self.assertNotIn("StepA", regenerated["COMPBOT"])
            updated_report = report.read_text(encoding="utf-8")
            self.assertIn("## COMPBOT", updated_report)
            self.assertIn("## WOODBOT", updated_report)
            self.assertIn("old_wood.wpilog", updated_report)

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
        self.assertIn("Map.ofEntries(", java)
        self.assertIn('"VelocityRpm"', java)
        self.assertIn("new MetricBaseline(900.0000, 1100.0000)", java)
        self.assertIn("log_a.wpilog", java)
        self.assertIn("public static MetricBaseline get(", java)

        with tempfile.TemporaryDirectory() as tmp:
            returncode, stderr = compile_java(java, tmp)
            self.assertEqual(returncode, 0, f"generated Java failed to compile:\n{stderr}")

    def test_generated_java_compiles_for_full_check_profile(self):
        """The real check profile has 15 steps, more than Map.of()'s 10-pair limit."""
        steps = [
            "IntakePivotDeploy",
            "IntakePivotStow",
            "IntakeRollerForward",
            "IntakeRollerReverse",
            "IndexerForward",
            "IndexerReverse",
            "HoodUp",
            "HoodDown",
            "FlywheelSpinup",
            "FlywheelSpindown",
            "FlywheelKickerForward",
            "FlywheelKickerReverse",
            "HopperRollerForward",
            "HopperRollerReverse",
            "HopperSensor",
        ]
        bounds = {
            "min": 900.0,
            "max": 1100.0,
            "runs_used": 5,
            "runs_removed": 0,
            "observed_min": 950.0,
            "observed_max": 1050.0,
            "margin": 50.0,
        }
        robot_tables = {
            robot_type: {
                step: {
                    "PositionDegrees": bounds,
                    "StatorCurrentAmps": bounds,
                }
                for step in steps
            }
            for robot_type in baselines.ROBOT_TYPES
        }
        java = baselines.render_java(
            robot_tables, {robot_type: ["log.wpilog"] for robot_type in baselines.ROBOT_TYPES}
        )

        self.assertNotIn("));,", java)
        for robot_type in baselines.ROBOT_TYPES:
            self.assertIn(f"{robot_type} =\n      Map.ofEntries(", java)

        with tempfile.TemporaryDirectory() as tmp:
            returncode, stderr = compile_java(java, tmp)
            self.assertEqual(returncode, 0, f"generated Java failed to compile:\n{stderr}")

    def test_generated_java_from_advantagekit_logs_compiles(self):
        with tempfile.TemporaryDirectory() as tmp:
            logs = []
            for index in range(5):
                path = Path(tmp) / f"akit_{index}.wpilog"
                advantagekit_capture_log(
                    path,
                    metrics={
                        ("HoodUp", "PositionDegrees"): 40.0 + index,
                        ("FlywheelSpinup", "VelocityMotor0Rpm"): 2000.0 + 10.0 * index,
                    },
                )
                logs.append(path)

            result, sources = baselines.build_baselines(logs, min_runs=5)
            self.assertIn("COMPBOT", result)
            java = baselines.render_java(result, sources)

            returncode, stderr = compile_java(java, tmp)
            self.assertEqual(returncode, 0, f"generated Java failed to compile:\n{stderr}")

    def test_empty_logs_generate_empty_baselines(self):
        result, sources = baselines.build_baselines([])
        self.assertEqual(result, {})
        self.assertEqual(sources, {})


if __name__ == "__main__":
    unittest.main()
