"""build_system_check_baselines.py — Generate system check baseline bounds from nominal logs.

Reads AdvantageKit .wpilog files recorded while running the system check in CAPTURE mode on a
healthy robot, extracts the aggregated metric values logged by each step
(`SystemCheck/Steps/<Step>/Metrics/<Metric>/Value`), and derives baseline bands for the runtime
`SystemCheckBaselines.java` lookup table.

Usage:
    python scripts/build_system_check_baselines.py                 # use logs/*.wpilog
    python scripts/build_system_check_baselines.py logs/a.wpilog logs/b.wpilog
    python scripts/build_system_check_baselines.py --robot-type COMPBOT --min-runs 5
    python scripts/build_system_check_baselines.py --verbose       # per-log parse timing

Workflow:
    1. Run the system check in CAPTURE mode on a known-good robot (several times, varying battery
       charge / load). Optionally pull logs with scripts/fetch_recent_logs.py.
    2. Run this script and review the report (docs/system-check-baselines.md).
    3. Commit the regenerated SystemCheckBaselines.java and report.

Robot type coverage:
    Bounds are only generated for robot types that appear in the input logs. A robot type with no
    capture runs in the current invocation keeps the declaration it already had in the output file
    verbatim, so a single-robot run (e.g. `--robot-type COMPBOT` or a folder holding only CompBot
    logs) never wipes committed baselines for the other robots. Delete the output file to reset all
    tables to empty.

AdvantageKit logs store outputs under a "/RealOutputs/" table and metadata under "/RealMetadata/";
the output-table prefix (and any leading slash) is stripped while parsing, so logs pulled from the
robot and unprefixed test fixtures both work.

A log may contain multiple system check runs (for example a CAPTURE run followed by a CHECK run).
`SystemCheck/Mode` marks the start of each run, and the last completed CAPTURE run in the log is
used; other runs in the same log are ignored.
"""

import argparse
import math
import re
import statistics
import struct
import sys
import time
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

DOUBLE_STRUCT = struct.Struct("<d")

WPILOG_MAGIC = b"WPILOG"
WPILOG_HEADER_PREFIX_LEN = 12
MIN_WPILOG_VERSION = 0x0100

CONTROL_START = 0
CONTROL_FINISH = 1
CONTROL_SET_METADATA = 2

# AdvantageKit's LogTable root prefix is "/", so it writes outputs under "/RealOutputs/" and
# metadata under "/RealMetadata/". Real robot logs therefore name our keys
# "/RealOutputs/SystemCheck/Mode" and "/RealMetadata/RobotType". The output-table prefix (and any
# leading slash) is stripped while parsing so prefixed (AdvantageKit) and bare (test fixture) names
# resolve to the same key. Replay tables are deliberately left alone so a replay log cannot be
# mistaken for a capture run from the robot.
ENTRY_PREFIXES = (
    "/RealOutputs/",
    "RealOutputs/",
    "/",
)

MODE_KEY = "SystemCheck/Mode"
ROBOT_TYPE_KEY = "SystemCheck/RobotType"
COMPLETED_KEY = "SystemCheck/Overall/Completed"
METADATA_ROBOT_TYPE_KEY = "RealMetadata/RobotType"


class WPILogFormatError(Exception):
    """Raised when a .wpilog file cannot be parsed."""


def read_uint(data, offset, length):
    """Reads a little-endian unsigned int of 1-4 bytes without allocating a slice."""
    if length == 1:
        return data[offset]
    if length == 2:
        return data[offset] | (data[offset + 1] << 8)
    if length == 3:
        return data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
    return int.from_bytes(data[offset : offset + 4], "little")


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


def normalize_entry_name(name):
    """Strips the AdvantageKit table prefix from a WPILog entry name."""
    for prefix in ENTRY_PREFIXES:
        if name.startswith(prefix):
            return name[len(prefix) :]
    return name


def is_interesting_entry(name):
    """Only track entries needed to evaluate and extract system check runs."""
    if name in (MODE_KEY, ROBOT_TYPE_KEY, COMPLETED_KEY, METADATA_ROBOT_TYPE_KEY):
        return True
    return METRIC_VALUE_PATTERN.match(name) is not None


def read_wpilog(path, stats=None, run_groups=None):
    """Parse a WPILog file.

    Returns a dict of interesting entry name -> last decoded value. Entry names are normalized by
    normalize_entry_name() so AdvantageKit's "/RealOutputs/" prefix and leading "/" are stripped
    (metadata keeps the "RealMetadata/" table name). Only entries needed for system check capture
    extraction are retained to keep memory bounded on large logs.

    When `run_groups` is a list, it is extended with one value dict per system check run found in
    the log, in log order (see group_run_events()). If stats is a dict it is populated with "bytes"
    and "records" counts.

    Whether an entry is interesting is decided once when its CONTROL_START record is parsed, so the
    per-record loop only does a dict lookup (no string/regex work per record).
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

    # entry id -> (normalized name, type) for interesting entries, None for everything else
    entries = {}
    values = {}
    events = [] if run_groups is not None else None
    record_count = 0

    while pos < size:
        len_byte = data[pos]
        entry_len = (len_byte & 0x3) + 1
        size_len = ((len_byte >> 2) & 0x3) + 1
        timestamp_len = ((len_byte >> 4) & 0x7) + 1
        payload_start = pos + 1 + entry_len + size_len + timestamp_len
        if payload_start > size:
            break
        entry_id = read_uint(data, pos + 1, entry_len)
        record_size = read_uint(data, pos + 1 + entry_len, size_len)
        payload_end = payload_start + record_size
        if payload_end > size:
            break
        pos = payload_end
        record_count += 1

        if entry_id == 0:
            # Control record (rare, so slicing the payload is fine)
            payload = data[payload_start:payload_end]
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
                name = normalize_entry_name(name)
                entries[new_id] = (name, entry_type) if is_interesting_entry(name) else None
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
        if entry_type == "double" and record_size >= DOUBLE_STRUCT.size:
            value = DOUBLE_STRUCT.unpack_from(data, payload_start)[0]
        else:
            value = decode_value(entry_type, data[payload_start:payload_end])
        if value is not None:
            values[name] = value
            if events is not None:
                events.append((name, value))

    if stats is not None:
        stats["bytes"] = size
        stats["records"] = record_count
    if run_groups is not None:
        run_groups.extend(group_run_events(events))
    return values


def group_run_events(events):
    """Groups ordered (name, value) events into one value dict per system check run.

    `SystemCheck/Mode` is written once by SystemCheck.beginRun() at the start of every run, so it
    marks run boundaries. Log-level metadata written once at startup (RealMetadata/RobotType) is
    carried into every run as a fallback for that run's robot type.
    """
    metadata_robot_type = None
    for name, value in events:
        if name == METADATA_ROBOT_TYPE_KEY and isinstance(value, str):
            metadata_robot_type = value
    runs = []
    current = None
    for name, value in events:
        if name == MODE_KEY:
            current = {}
            runs.append(current)
        if current is None:
            continue
        current[name] = value
    for run in runs:
        if METADATA_ROBOT_TYPE_KEY not in run and metadata_robot_type is not None:
            run[METADATA_ROBOT_TYPE_KEY] = metadata_robot_type
    return runs


def extract_capture_runs(path, verbose=False):
    """Extract every completed capture run from a log.

    AdvantageKit writes one log per robot runtime, so a single log can contain several capture
    runs (one per press of the capture binding). Every completed CAPTURE run is returned, in log
    order, as a dict with robot_type, mode, completed, metrics ({step: {metric: value}}) and path.
    Returns an empty list when the log has no completed CAPTURE run, and prints a warning
    explaining why. When verbose is true, a one-line parse summary (size, record count, elapsed
    time) is printed for every log.
    """
    stats = {}
    runs = []
    started = time.perf_counter()
    try:
        read_wpilog(path, stats, run_groups=runs)
    except (OSError, WPILogFormatError) as error:
        print(f"WARNING: skipping {Path(path).name}: {error}", file=sys.stderr)
        return []
    if verbose:
        print(
            f"Parsed {Path(path).name}: {stats.get('bytes', 0) / 1.0e6:.1f} MB, "
            f"{stats.get('records', 0):,} records in {time.perf_counter() - started:.2f}s"
        )

    capture_runs = [
        run
        for run in runs
        if run.get(MODE_KEY) == "CAPTURE" and run.get(COMPLETED_KEY) is True
    ]
    if not capture_runs:
        modes = ", ".join(str(run.get(MODE_KEY)) for run in runs) or "none"
        print(
            f"WARNING: skipping {Path(path).name}: no completed CAPTURE run (runs: {modes})",
            file=sys.stderr,
        )
        return []

    extracted = []
    for values in capture_runs:
        robot_type = values.get(ROBOT_TYPE_KEY) or values.get(METADATA_ROBOT_TYPE_KEY)
        if not isinstance(robot_type, str) or robot_type not in ROBOT_TYPES:
            print(
                f"WARNING: skipping a capture run in {Path(path).name}: "
                f"unknown robot type {robot_type!r}",
                file=sys.stderr,
            )
            continue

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
            print(
                f"WARNING: skipping a capture run in {Path(path).name}: no metric values found",
                file=sys.stderr,
            )
            continue

        extracted.append(
            {
                "path": Path(path).name,
                "robot_type": robot_type,
                "metrics": metrics,
            }
        )

    return extracted


def extract_capture_run(path, verbose=False):
    """Extract the last completed capture run from a log.

    Thin wrapper around `extract_capture_runs` kept for callers that only need one run (the
    baseline builder collects every run). Returns None when the log has no completed CAPTURE run.
    """
    runs = extract_capture_runs(path, verbose=verbose)
    return runs[-1] if runs else None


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
        if all(value == median for value in values):
            return list(values), 0
        if median == 0.0:
            # Most runs sit at zero, so the MAD carries no scale information. Every relative
            # threshold collapses to zero here and would discard every non-zero run, emitting a
            # band around zero that a healthy robot then fails. Keep all runs and let the margin
            # absorb the spread.
            return list(values), 0
        # At least half the runs equal the median, so the raw MAD threshold (zero) would drop
        # every other run. Fall back to a relative threshold so a gross outlier is still
        # rejected without discarding small legitimate spread.
        threshold = 0.5 * abs(median)
    else:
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
    if removed > 0:
        print(
            f"WARNING: trimmed {removed} outlier run(s) for {metric_name}",
            file=sys.stderr,
        )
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
                    percentile_min_runs=DEFAULT_PERCENTILE_MIN_RUNS, robot_type_filter=None,
                    verbose=False):
    """Collects metrics across capture runs and computes baselines.

    Returns (baselines, source_summary) where baselines maps
    robot_type -> step -> metric -> bounds dict.
    """
    runs_by_type = {}
    for log in logs:
        for run in extract_capture_runs(log, verbose=verbose):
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


def extract_existing_robot_tables(existing_java):
    """Extracts robot baseline declarations from an existing generated output file.

    Returns a dict of robot_type -> declaration text (the whole
    `private static final Map<String, Map<String, MetricBaseline>> TYPE = ...;` statement) for each
    robot type declared in the file. Used to keep committed baselines for robot types that have no
    capture runs in the current invocation.
    """
    tables = {}
    if not existing_java:
        return tables
    for robot_type in ROBOT_TYPES:
        prefix = f"  private static final Map<String, Map<String, MetricBaseline>> {robot_type} ="
        start = existing_java.find(prefix)
        if start == -1:
            continue
        # Declarations are emitted as a single statement followed by a blank line, and the entries
        # themselves never contain a blank line.
        end = existing_java.find("\n\n", start)
        text = existing_java[start:] if end == -1 else existing_java[start:end]
        text = text.rstrip()
        if text.endswith(";"):
            tables[robot_type] = text
    return tables


def render_java(baselines, source_summary, robot_type_filter=None, preserved_tables=None):
    """Renders the generated SystemCheckBaselines.java source.

    preserved_tables maps robot type -> declaration text to keep verbatim for robot types with no
    generated baselines in this run (see extract_existing_robot_tables).
    """
    preserved_tables = preserved_tables or {}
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
            preserved = preserved_tables.get(robot_type)
            if preserved:
                lines.append(
                    f"// {robot_type}: preserved from the previous output file "
                    "(no capture runs for this robot type in this run)"
                )
                lines.append(preserved)
            else:
                lines.append(f"  private static final Map<String, Map<String, MetricBaseline>> {robot_type} = Map.of();")
            lines.append("")
            continue
        lines.append(
            f"  private static final Map<String, Map<String, MetricBaseline>> {robot_type} ="
        )
        # Map.of() has no varargs overload (max 10 pairs), and the check profile has more steps
        # than that, so both tables are emitted with Map.ofEntries().
        lines.append("      Map.ofEntries(")
        step_entries = []
        for step in sorted(step_table):
            metric_table = step_table[step]
            metric_entries = []
            for metric in sorted(metric_table):
                bounds = metric_table[metric]
                metric_entries.append(
                    f'                  Map.entry(\n'
                    f'                      "{metric}",\n'
                    f"                      new MetricBaseline("
                    f"{format_double(bounds['min'])}, {format_double(bounds['max'])}))"
                )
            metric_block = ",\n".join(metric_entries)
            step_entries.append(
                f'          Map.entry(\n'
                f'              "{step}",\n'
                f"              Map.ofEntries(\n{metric_block}))"
            )
        lines.append(",\n".join(step_entries) + ");")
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


def extract_report_sections(report_text):
    """Extracts per-robot markdown sections from an existing report, keyed by robot type."""
    sections = {}
    if not report_text:
        return sections
    current_type = None
    current_lines = []
    for line in report_text.splitlines():
        if line.startswith("## "):
            if current_type is not None:
                sections[current_type] = "\n".join(current_lines).rstrip()
            candidate = line[len("## ") :].strip()
            current_type = candidate if candidate in ROBOT_TYPES else None
            current_lines = [line]
        elif current_type is not None:
            current_lines.append(line)
    if current_type is not None:
        sections[current_type] = "\n".join(current_lines).rstrip()
    return sections


def render_report(
    baselines,
    source_summary,
    min_runs,
    margin_fraction,
    percentile_min_runs,
    preserved_sections=None,
    preserved_types=(),
):
    """Renders the human-readable baseline report markdown.

    `preserved_types` are robot types whose generated Java baselines were kept from the previous
    output file; their previous report sections (`preserved_sections`) are carried over verbatim
    (with a note) so the report stays consistent with the committed Java.
    """
    preserved_sections = preserved_sections or {}
    preserved_types = [robot_type for robot_type in ROBOT_TYPES if robot_type in preserved_types]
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
    if not baselines and not preserved_types:
        lines += ["_No capture logs with enough runs were found._", ""]
        return "\n".join(lines)

    for robot_type in sorted(set(baselines) | set(preserved_types)):
        if robot_type not in baselines:
            section = preserved_sections.get(robot_type)
            if section:
                heading, _, body = section.partition("\n")
                lines += [heading, ""]
                lines.append(
                    "_Preserved from the previous report; no capture runs for this robot type "
                    "in this run._"
                )
                lines.append("")
                if body.strip():
                    lines += [body.strip(), ""]
            else:
                lines += [
                    f"## {robot_type}",
                    "",
                    "_Baselines preserved from the previous generated Java file; no capture "
                    "runs for this robot type in this run._",
                    "",
                ]
            continue
        lines += [f"## {robot_type}", ""]
        logs = source_summary.get(robot_type, [])
        lines.append(f"Source logs ({len(logs)}): {', '.join(f'`{log}`' for log in logs)}")
        lines.append("")
        lines += [
            "| Step | Metric | Runs | Runs removed | Observed min | Observed max "
            "| Baseline min | Baseline max |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |",
        ]
        for step in sorted(baselines[robot_type]):
            for metric in sorted(baselines[robot_type][step]):
                bounds = baselines[robot_type][step][metric]
                lines.append(
                    f"| {step} | {metric} | {bounds['runs_used']} | "
                    f"{bounds.get('runs_removed', 0)} | "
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
    parser.add_argument(
        "--robot-type",
        choices=ROBOT_TYPES,
        help="only generate baselines for this robot type (existing baselines for other robot "
        "types are preserved verbatim)",
    )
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
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="print per-log parse time, file size, and record count",
    )
    args = parser.parse_args(argv)

    started = time.perf_counter()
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
        verbose=args.verbose,
    )

    output_path = Path(args.output)
    preserved_tables = {}
    if output_path.exists():
        preserved_tables = extract_existing_robot_tables(output_path.read_text(encoding="utf-8"))

    java_source = render_java(
        baselines,
        source_summary,
        robot_type_filter=args.robot_type,
        preserved_tables=preserved_tables,
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(java_source, encoding="utf-8")

    preserved_types = [
        robot_type
        for robot_type in ROBOT_TYPES
        if robot_type in preserved_tables and not baselines.get(robot_type)
    ]
    if preserved_types:
        print(
            "Keeping existing baselines for robot type(s) without capture runs in this run: "
            + ", ".join(preserved_types),
            file=sys.stderr,
        )

    report_path = Path(args.report)
    preserved_report_sections = {}
    if report_path.exists():
        preserved_report_sections = extract_report_sections(
            report_path.read_text(encoding="utf-8")
        )
    report_text = render_report(
        baselines,
        source_summary,
        args.min_runs,
        args.margin_fraction,
        args.percentile_min_runs,
        preserved_sections=preserved_report_sections,
        preserved_types=preserved_types,
    )
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(report_text, encoding="utf-8")

    metric_count = sum(
        len(metrics)
        for steps in baselines.values()
        for metrics in steps.values()
    )
    print(
        f"Generated {output_path} with {metric_count} baseline(s) "
        f"across {len(baselines)} robot type(s). Report: {report_path} "
        f"({time.perf_counter() - started:.2f}s)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
