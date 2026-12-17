"""build_system_check_baselines.py — Generate system check baseline bounds from nominal logs.

Reads AdvantageKit .wpilog files recorded while running the system check in CAPTURE mode on a
healthy robot, extracts the aggregated metric values logged by each step
(`SystemCheck/Steps/<Step>/Metrics/<Metric>/Value`), and derives baseline bands for the runtime
`SystemCheckBaselines.java` lookup table.

Usage:
    python scripts/build_system_check_baselines.py                 # use logs/*.wpilog
    python scripts/build_system_check_baselines.py logs/a.wpilog logs/b.wpilog
    python scripts/build_system_check_baselines.py --robot-type COMPBOT --min-runs 5

Workflow:
    1. Run the system check in CAPTURE mode on a known-good robot (several times, varying battery
       charge / load). Optionally pull logs with scripts/fetch_recent_logs.py.
    2. Run this script and review the report (docs/system-check-baselines.md).
    3. Commit the regenerated SystemCheckBaselines.java and report.

One well-formed capture run per log file is assumed; if a log contains multiple runs, only the
last logged value of each metric is used.
"""

import argparse
import math
import re
import statistics
import struct
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LOGS_DIR = REPO_ROOT / "logs"
DEFAULT_OUTPUT = (
    REPO_ROOT
    / "src"
    / "main"
    / "java"
    / "frc"
    / "robot"
    / "SystemCheck"
    / "SystemCheckBaselines.java"
)
DEFAULT_REPORT = REPO_ROOT / "docs" / "system-check-baselines.md"

DEFAULT_MIN_RUNS = 5
DEFAULT_MARGIN_FRACTION = 0.25
DEFAULT_PERCENTILE_MIN_RUNS = 10
PERCENTILE_LOW = 5.0
PERCENTILE_HIGH = 95.0
MAD_SCALE_THRESHOLD = 3.0
MAD_NORMAL_SCALE = 1.4826
MIN_VALID_METRICS = 1

# Lower bounds on the margin added around observed values, keyed by metric name suffix (units).
# Prevents bands collapsing to zero width when nominal runs are nearly identical.
ABSOLUTE_MARGIN_FLOORS = {
    "Rpm": 50.0,
    "Amps": 1.0,
    "Degrees": 1.0,
    "Meters": 0.02,
    "Volts": 0.2,
}
DEFAULT_ABSOLUTE_MARGIN_FLOOR = 0.1

ROBOT_TYPES = ("COMPBOT", "PRACTICEBOT", "WOODBOT")

METRIC_VALUE_PATTERN = re.compile(r"^SystemCheck/Steps/([^/]+)/Metrics/([^/]+)/Value$")

WPILOG_MAGIC = b"WPILOG"
WPILOG_HEADER_PREFIX_LEN = 12
MIN_WPILOG_VERSION = 0x0100

CONTROL_START = 0
CONTROL_FINISH = 1
CONTROL_SET_METADATA = 2

MODE_KEY = "SystemCheck/Mode"
ROBOT_TYPE_KEY = "SystemCheck/RobotType"
COMPLETED_KEY = "SystemCheck/Overall/Completed"
METADATA_ROBOT_TYPE_KEY = "RealMetadata/RobotType"


class WPILogFormatError(Exception):
    """Raised when a .wpilog file cannot be parsed."""


def read_inner_string(data, offset):
    """Read a length-prefixed UTF-8 string from data at offset. Returns (text, next_offset)."""
    if offset + 4 > len(data):
        raise WPILogFormatError("Truncated string length")
    length = int.from_bytes(data[offset : offset + 4], "little")
    start = offset + 4
    end = start + length
    if end > len(data):
        raise WPILogFormatError("Truncated string data")
    return data[start:end].decode("utf-8", errors="replace"), end


def decode_value(entry_type, data):
    """Decode a data record payload for the supported WPILOG types."""
    if entry_type == "double" and len(data) >= 8:
        return struct.unpack("<d", data[:8])[0]
    if entry_type == "float" and len(data) >= 4:
        return struct.unpack("<f", data[:4])[0]
    if entry_type == "int64" and len(data) >= 8:
        return struct.unpack("<q", data[:8])[0]
    if entry_type == "boolean" and len(data) >= 1:
        return data[0] != 0
    if entry_type == "string":
        return data.decode("utf-8", errors="replace")
    return None


def is_interesting_entry(name):
    """Only track entries needed to evaluate and extract system check runs."""
    if name in (MODE_KEY, ROBOT_TYPE_KEY, COMPLETED_KEY, METADATA_ROBOT_TYPE_KEY):
        return True
    return METRIC_VALUE_PATTERN.match(name) is not None


def read_wpilog(path):
    """Parse a WPILog file.

    Returns a dict of interesting entry name -> last decoded value. Only entries needed for
    system check capture extraction are retained to keep memory bounded on large logs.
    """
    data = Path(path).read_bytes()
    if len(data) < WPILOG_HEADER_PREFIX_LEN or data[:6] != WPILOG_MAGIC:
        raise WPILogFormatError("Not a WPILOG file")
    version = int.from_bytes(data[6:8], "little")
    if version < MIN_WPILOG_VERSION:
        raise WPILogFormatError(f"Unsupported WPILOG version 0x{version:04x}")
    extra_len = int.from_bytes(data[8:12], "little")
    pos = WPILOG_HEADER_PREFIX_LEN + extra_len
    size = len(data)

    entries = {}  # entry id -> (name, type)
    values = {}

    while pos < size:
        len_byte = data[pos]
        entry_len = (len_byte & 0x3) + 1
        size_len = ((len_byte >> 2) & 0x3) + 1
        timestamp_len = ((len_byte >> 4) & 0x7) + 1
        header_len = 1 + entry_len + size_len + timestamp_len
        header_end = pos + header_len
        if header_end > size:
            break
        entry_id = int.from_bytes(data[pos + 1 : pos + 1 + entry_len], "little")
        record_size = int.from_bytes(
            data[pos + 1 + entry_len : pos + 1 + entry_len + size_len], "little"
        )
        payload_start = header_end
        payload_end = payload_start + record_size
        if payload_end > size:
            break
        payload = data[payload_start:payload_end]
        pos = payload_end

        if entry_id == 0:
            # Control record
            if not payload:
                continue
            control_type = payload[0]
            if control_type == CONTROL_START and len(payload) >= 5:
                new_id = int.from_bytes(payload[1:5], "little")
                try:
                    name, offset = read_inner_string(payload, 5)
                    entry_type, offset = read_inner_string(payload, offset)
                except WPILogFormatError:
                    continue
                entries[new_id] = (name, entry_type)
            elif control_type == CONTROL_FINISH and len(payload) >= 5:
                finished_id = int.from_bytes(payload[1:5], "little")
                entries.pop(finished_id, None)
            elif control_type == CONTROL_SET_METADATA:
                # Entry units/metadata changes are not needed for extraction.
                continue
            continue

        entry = entries.get(entry_id)
        if entry is None:
            continue
        name, entry_type = entry
        if not is_interesting_entry(name):
            continue
        value = decode_value(entry_type, payload)
        if value is not None:
            values[name] = value

    return values


def extract_capture_run(path):
    """Extract one capture run from a log.

    Returns a dict with robot_type, mode, completed, metrics ({step: {metric: value}}),
    or None if the log is not a usable capture run.
    """
    try:
        values = read_wpilog(path)
    except (OSError, WPILogFormatError) as error:
        print(f"WARNING: skipping {Path(path).name}: {error}", file=sys.stderr)
        return None

    robot_type = values.get(ROBOT_TYPE_KEY) or values.get(METADATA_ROBOT_TYPE_KEY)
    mode = values.get(MODE_KEY)
    completed = values.get(COMPLETED_KEY) is True

    if mode != "CAPTURE":
        return None
    if not completed:
        print(f"WARNING: skipping {Path(path).name}: capture run did not complete", file=sys.stderr)
        return None
    if not isinstance(robot_type, str) or robot_type not in ROBOT_TYPES:
        print(
            f"WARNING: skipping {Path(path).name}: unknown robot type {robot_type!r}",
            file=sys.stderr,
        )
        return None

    metrics = {}
    for name, value in values.items():
        match = METRIC_VALUE_PATTERN.match(name)
        if not match:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            continue
        if not math.isfinite(value):
            print(
                f"WARNING: skipping non-finite {name} in {Path(path).name}",
                file=sys.stderr,
            )
            continue
        step, metric = match.groups()
        metrics.setdefault(step, {})[metric] = float(value)

    if not metrics:
        print(f"WARNING: skipping {Path(path).name}: no metric values found", file=sys.stderr)
        return None

    return {
        "path": Path(path).name,
        "robot_type": robot_type,
        "metrics": metrics,
    }


def percentile(sorted_values, percent):
    """Linearly interpolated percentile of an already-sorted non-empty list."""
    if len(sorted_values) == 1:
        return sorted_values[0]
    rank = (len(sorted_values) - 1) * (percent / 100.0)
    lower = int(math.floor(rank))
    upper = min(lower + 1, len(sorted_values) - 1)
    fraction = rank - lower
    return sorted_values[lower] + (sorted_values[upper] - sorted_values[lower]) * fraction


def absolute_margin_floor(metric_name):
    """Returns the minimum margin (in metric units) based on the metric name suffix."""
    for suffix, floor in ABSOLUTE_MARGIN_FLOORS.items():
        if metric_name.endswith(suffix):
            return floor
    return DEFAULT_ABSOLUTE_MARGIN_FLOOR


def trim_outliers(values):
    """Trims runs far from the median using MAD. Returns (kept_values, removed_count)."""
    if len(values) < 3:
        return list(values), 0
    median = statistics.median(values)
    deviations = [abs(value - median) for value in values]
    mad = statistics.median(deviations)
    if mad == 0.0:
        return list(values), 0
    threshold = MAD_SCALE_THRESHOLD * MAD_NORMAL_SCALE * mad
    kept = [value for value in values if abs(value - median) <= threshold]
    return kept, len(values) - len(kept)


def compute_bounds(
    values,
    metric_name,
    min_runs=DEFAULT_MIN_RUNS,
    margin_fraction=DEFAULT_MARGIN_FRACTION,
    percentile_min_runs=DEFAULT_PERCENTILE_MIN_RUNS,
):
    """Computes baseline bounds from nominal per-run values.

    Returns a dict with min, max, runs_used, observed_min, observed_max, margin, or None if there
    are not enough valid runs.
    """
    finite_values = [value for value in values if math.isfinite(value)]
    if len(finite_values) < min_runs:
        return None
    trimmed, removed = trim_outliers(finite_values)
    if len(trimmed) >= min_runs:
        used = trimmed
    else:
        print(
            f"WARNING: outlier trimming left only {len(trimmed)} runs for {metric_name}; "
            "keeping all values",
            file=sys.stderr,
        )
        used = finite_values
        removed = 0
    ordered = sorted(used)
    if len(ordered) >= percentile_min_runs:
        low = percentile(ordered, PERCENTILE_LOW)
        high = percentile(ordered, PERCENTILE_HIGH)
    else:
        low = ordered[0]
        high = ordered[-1]
    margin = max(margin_fraction * (high - low), absolute_margin_floor(metric_name))
    return {
        "min": low - margin,
        "max": high + margin,
        "runs_used": len(used),
        "runs_removed": removed,
        "observed_min": ordered[0],
        "observed_max": ordered[-1],
        "margin": margin,
    }


def build_baselines(logs, min_runs=DEFAULT_MIN_RUNS, margin_fraction=DEFAULT_MARGIN_FRACTION,
                    percentile_min_runs=DEFAULT_PERCENTILE_MIN_RUNS, robot_type_filter=None):
    """Collects metrics across capture runs and computes baselines.

    Returns (baselines, source_summary) where baselines maps
    robot_type -> step -> metric -> bounds dict.
    """
    runs_by_type = {}
    for log in logs:
        run = extract_capture_run(log)
        if run is None:
            continue
        if robot_type_filter and run["robot_type"] != robot_type_filter:
            continue
        runs_by_type.setdefault(run["robot_type"], []).append(run)

    baselines = {}
    for robot_type, runs in sorted(runs_by_type.items()):
        samples = {}
        for run in runs:
            for step, step_metrics in run["metrics"].items():
                for metric, value in step_metrics.items():
                    samples.setdefault(step, {}).setdefault(metric, []).append(value)
        robot_baselines = {}
        for step in sorted(samples):
            for metric in sorted(samples[step]):
                bounds = compute_bounds(
                    samples[step][metric],
                    metric,
                    min_runs=min_runs,
                    margin_fraction=margin_fraction,
                    percentile_min_runs=percentile_min_runs,
                )
                if bounds is None:
                    print(
                        f"WARNING: not enough runs for {robot_type}/{step}/{metric} "
                        f"({len(samples[step][metric])} < {min_runs}); skipped",
                        file=sys.stderr,
                    )
                    continue
                robot_baselines.setdefault(step, {})[metric] = bounds
        if robot_baselines:
            baselines[robot_type] = robot_baselines

    source_summary = {
        robot_type: [run["path"] for run in runs_by_type.get(robot_type, [])]
        for robot_type in sorted(runs_by_type)
    }
    return baselines, source_summary


def format_double(value):
    """Formats a double as a Java decimal literal."""
    return f"{value:.4f}"


def render_java(baselines, source_summary, robot_type_filter=None):
    """Renders the generated SystemCheckBaselines.java source."""
    generated_at = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    lines = [
        "// Copyright (c) FIRST and other WPILib contributors.",
        "// Open Source Software; you can modify and/or share it under the terms of",
        "// the WPILib BSD license file in the root directory of this project.",
        "",
        "// GENERATED FILE - DO NOT EDIT BY HAND.",
        "// Produced by scripts/build_system_check_baselines.py from logs of known-good runs.",
        f"// Generated: {generated_at}",
    ]
    if robot_type_filter:
        lines.append(f"// Robot type filter: {robot_type_filter}")
    for robot_type in sorted(source_summary):
        logs = source_summary[robot_type]
        lines.append(f"// {robot_type} capture logs ({len(logs)}): {', '.join(logs) if logs else 'none'}")
    lines += [
        "",
        "package frc.robot.SystemCheck;",
        "",
        "import frc.robot.Constants.RobotType;",
        "import java.util.Map;",
        "",
        "/** Baseline operating bands generated from nominal system check capture logs. */",
        "public final class SystemCheckBaselines {",
        "  private SystemCheckBaselines() {}",
        "",
    ]

    for robot_type in ROBOT_TYPES:
        step_table = baselines.get(robot_type, {})
        if not step_table:
            lines.append(f"  private static final Map<String, Map<String, MetricBaseline>> {robot_type} = Map.of();")
            lines.append("")
            continue
        lines.append(
            f"  private static final Map<String, Map<String, MetricBaseline>> {robot_type} ="
        )
        lines.append("      Map.of(")
        step_entries = []
        for step in sorted(step_table):
            metric_table = step_table[step]
            metric_entries = []
            for metric in sorted(metric_table):
                bounds = metric_table[metric]
                metric_entries.append(
                    f'              "{metric}", new MetricBaseline({format_double(bounds["min"])}, '
                    f'{format_double(bounds["max"])})'
                )
            metric_block = ",\n".join(metric_entries)
            step_entries.append(f'          "{step}",\n          Map.of(\n{metric_block}));')
        lines.append(",\n".join(step_entries))
        lines.append("  );")
        lines.append("")

    lines += [
        "  /**",
        "   * Returns the generated baseline for a step metric on a robot type.",
        "   *",
        "   * @param robotType robot configuration",
        "   * @param stepName system check step name",
        "   * @param metricName metric name within the step",
        "   * @return baseline bounds, or {@code null} if none was generated",
        "   */",
        "  public static MetricBaseline get(RobotType robotType, String stepName, String metricName) {",
        "    Map<String, Map<String, MetricBaseline>> robotTable =",
        "        switch (robotType) {",
    ]
    for robot_type in ROBOT_TYPES:
        lines.append(f"          case {robot_type} -> {robot_type};")
    lines += [
        "          default -> Map.of();",
        "        };",
        "    Map<String, MetricBaseline> stepTable = robotTable.get(stepName);",
        "    if (stepTable == null) {",
        "      return null;",
        "    }",
        "    return stepTable.get(metricName);",
        "  }",
        "}",
        "",
    ]
    return "\n".join(lines)


def render_report(baselines, source_summary, min_runs, margin_fraction, percentile_min_runs):
    """Renders the human-readable baseline report markdown."""
    lines = [
        "# System Check Baselines",
        "",
        "Generated by `scripts/build_system_check_baselines.py` from logs of known-good system",
        "check runs (CAPTURE mode). Do not edit by hand; re-run the script after collecting new",
        "capture logs.",
        "",
        f"- Minimum runs per metric: {min_runs}",
        f"- Margin fraction of observed range: {margin_fraction}",
        f"- Percentile bounds used at >= {percentile_min_runs} runs (p{PERCENTILE_LOW:g}/p{PERCENTILE_HIGH:g})",
        "",
    ]
    if not baselines:
        lines += ["_No capture logs with enough runs were found._", ""]
        return "\n".join(lines)

    for robot_type in sorted(baselines):
        lines += [f"## {robot_type}", ""]
        logs = source_summary.get(robot_type, [])
        lines.append(f"Source logs ({len(logs)}): {', '.join(f'`{log}`' for log in logs)}")
        lines.append("")
        lines += [
            "| Step | Metric | Runs | Observed min | Observed max | Baseline min | Baseline max |",
            "| --- | --- | --- | --- | --- | --- | --- |",
        ]
        for step in sorted(baselines[robot_type]):
            for metric in sorted(baselines[robot_type][step]):
                bounds = baselines[robot_type][step][metric]
                lines.append(
                    f"| {step} | {metric} | {bounds['runs_used']} | "
                    f"{bounds['observed_min']:.4f} | {bounds['observed_max']:.4f} | "
                    f"{bounds['min']:.4f} | {bounds['max']:.4f} |"
                )
        lines.append("")
    return "\n".join(lines)


def collect_log_paths(args):
    """Resolves input log file paths from CLI arguments."""
    if args.logs:
        return [Path(log) for log in args.logs]
    logs_dir = Path(args.logs_dir)
    if not logs_dir.exists():
        return []
    return sorted(logs_dir.rglob("*.wpilog"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="*", help="explicit .wpilog files (default: all in --logs-dir)")
    parser.add_argument("--logs-dir", default=str(DEFAULT_LOGS_DIR), help="directory to search for .wpilog files")
    parser.add_argument("--robot-type", choices=ROBOT_TYPES, help="only generate baselines for this robot type")
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT), help="generated Java output path")
    parser.add_argument("--report", default=str(DEFAULT_REPORT), help="markdown report output path")
    parser.add_argument("--min-runs", type=int, default=DEFAULT_MIN_RUNS, help="minimum capture runs per metric")
    parser.add_argument(
        "--margin-fraction",
        type=float,
        default=DEFAULT_MARGIN_FRACTION,
        help="margin added around the observed range as a fraction of that range",
    )
    parser.add_argument(
        "--percentile-min-runs",
        type=int,
        default=DEFAULT_PERCENTILE_MIN_RUNS,
        help="use percentile bounds instead of min/max when at least this many runs exist",
    )
    args = parser.parse_args(argv)

    logs = collect_log_paths(args)
    if not logs:
        print(
            "WARNING: no .wpilog files found; generating empty baseline tables",
            file=sys.stderr,
        )
    baselines, source_summary = build_baselines(
        logs,
        min_runs=args.min_runs,
        margin_fraction=args.margin_fraction,
        percentile_min_runs=args.percentile_min_runs,
        robot_type_filter=args.robot_type,
    )

    java_source = render_java(baselines, source_summary, robot_type_filter=args.robot_type)
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(java_source, encoding="utf-8")

    report_text = render_report(
        baselines, source_summary, args.min_runs, args.margin_fraction, args.percentile_min_runs
    )
    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(report_text, encoding="utf-8")

    metric_count = sum(
        len(metrics)
        for steps in baselines.values()
        for metrics in steps.values()
    )
    print(
        f"Generated {output_path} with {metric_count} baseline(s) "
        f"across {len(baselines)} robot type(s). Report: {report_path}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
