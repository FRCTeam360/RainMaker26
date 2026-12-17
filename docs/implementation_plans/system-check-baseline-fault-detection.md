# System Check Baseline Fault Detection — Implementation Plan

## Goal

Turn the existing fire-and-forget `RobotContainer.runSystemsTest()` sequence into a
**measurement-based system check** that compares live operating values against baselines
**derived automatically from logs of known-good runs**, and reports hardware faults
(disconnected motors, slipped belts, binding mechanisms, dead rollers, unresponsive sensors)
instead of relying on an operator watching the robot.

Success looks like:

1. Run the check profile in **capture mode** on a healthy robot, pull the logs, and run one
   script — the script turns those logs into committed baseline bounds. No hand-typed tuning
   values.
2. In test mode, press one button and the Driver Station / AdvantageKit shows PASS/FAIL per
   mechanism with the measured value and the baseline band it violated.

---

## Current State

- `RobotContainer.runSystemsTest()` (around line 632) is a sequential list of
  `Commands.waitSeconds(...).deadlineFor(actuatorCommand)` steps. It exercises intake pivot,
  intake roller, indexer, hood, flywheel kicker, hopper roller, flywheel, but:
  - It never reads back any telemetry. A disconnected motor or jammed mechanism looks identical to
    a healthy one.
  - It has no per-step interrupt cleanup if the sequence is cancelled mid-way.
- Test mode (`onTestEnable()`, `configureIndependentModeBindings()`) already decouples the
  superstructure (`ControlState.INDEPENDENT`) and gives manual actuator bindings on `driverCont`.
- Alerts from issue #545 (`Alert` in `Flywheel`, `Hood`, `IntakePivot`) report connectivity only;
  they do not validate that a mechanism actually moves or draws expected current when commanded.
- Every subsystem IO already exposes the telemetry the baselines need, and it is already logged
  via `Logger.processInputs` under these prefixes:
  - `Subsystems/Flywheel` (`velocities[]`, `statorCurrents[]`, `supplyCurrents[]`, `connected[]`)
  - `Subsystems/FlywheelKicker`, `Subsystems/Indexer`, `Subsystems/HopperRoller`, `Subsystems/Hood`
  - `Subsystems/IntakePivot`, `Subsystems/IntakeRoller` (per-motor arrays)
  - `Subsystems/HopperSensor` (`distanceMeters`, `sensorActivated`, `connected`)
- `scripts/fetch_recent_logs.py` already pulls `.wpilog` files into `logs/`, giving us the log
  supply for baseline generation.

---

## Design Overview

### 1. Declarative check model

Create a small, hardware-agnostic check framework under `frc/robot/SystemCheck/`.
One check = one commanded actuation + one or more measured assertions.

```java
// A single numeric assertion against baseline bounds loaded from the generated baseline data
public record MetricBounds(String name, String unit, double min, double max) {}

// Sampled over a window; aggregation matches exactly what the baseline builder computes per log
public enum Aggregation { MEAN, MAX, MIN, FINAL }

// One measured check: pull a value from a subsystem, compare to generated bounds
public record MetricCheck(
    String metricName,
    String unit,
    Aggregation aggregation,
    DoubleSupplier measurement) {}

public enum CheckResult { PASS, FAIL, SKIPPED, ERROR }

public record SystemCheckStep(
    String name,                 // e.g. "FlywheelSpinup" — also the baseline lookup key
    Command actuation,           // finite command or stop command
    double settleSeconds,        // ignore samples while mechanism accelerates
    double sampleSeconds,        // window over which metrics are sampled
    List<MetricCheck> checks,
    boolean requiresConnected) {}
```

Runner behavior per step (all accumulators preallocated at construction; no allocation in
`periodic()`):

1. Stop the previous actuation.
2. Schedule the actuation command; wait `settleSeconds`.
3. Sample `measurement.getAsDouble()` every loop for `sampleSeconds` (accumulate sum/max/min/last
   and count — no lists).
4. Aggregate per `Aggregation` and log the aggregate **every run, in every mode** under
   `SystemCheck/Steps/<StepName>/Metrics/<MetricName>/Value`. This same logged value is what the
   baseline tool reads, so measurement semantics are identical between capture and check.
5. Stop actuation (`stop()` command) before the next step — guaranteed on interrupt.
6. In `CHECK` mode, compare against the generated bounds and report; in `CAPTURE` mode, skip the
   comparison and only log the measured aggregates.

Every step and the whole sequence must be finite: wrap each step in a timeout
(`Commands.waitSeconds(maxStepSeconds).deadlineFor(stepCommand)`) so a dead sensor or a
non-finishing command cannot stall the check.

### 2. Baseline source: known-good logs

Baselines are **measured from logs of nominal runs**, not authored by hand.

**Capture mode.** `SystemCheck` supports two modes, bound in test mode (independent bindings on
`driverCont`):

- `CAPTURE` (`leftStick` in independent mode) — run the exact same step sequence and timing as a
  real check, but perform no pass/fail assertions. It still logs each step's aggregate values.
- `CHECK` (`back` in independent mode) — normal mode: run steps, evaluate generated bounds,
  report results.

Because capture and check execute the *same* actuation profile, the operating conditions of the
baseline logs match the conditions being tested (same duty cycle / setpoint / settle and sample
windows). That is what makes log-derived bounds meaningful.

**What makes a log "nominal".** `Robot.java` records `Logger.recordMetadata("RobotType", ...)`
at startup alongside the existing metadata. Because `Logger.recordMetadata` only works before
`Logger.start()`, per-run values are logged as outputs by `SystemCheck` when a run begins:

- `SystemCheck/RobotType`
- `SystemCheck/Mode`
- `SystemCheck/RunId`
- `SystemCheck/Overall/Completed` (false at start, true on normal completion)

A log is accepted as a baseline input only if:

- it contains a completed `CAPTURE` run (`SystemCheck/Mode == CAPTURE` and
  `SystemCheck/Overall/Completed == true`),
- its `RobotType` matches the baseline target (CompBot, PracticeBot, WoodBot),
- it came from a robot known to be mechanically healthy (human judgment — logs are collected in
  `logs/` and explicitly passed to the tool),
- at least `MIN_BASELINE_RUNS` (proposed: 5) captured runs exist, spanning different battery
  charge levels and loaded/unloaded conditions (e.g. some runs with balls in the hopper).

**Extraction tool.** New script `scripts/build_system_check_baselines.py` (consistent with the
existing `scripts/*.py` tooling):

1. Takes input `.wpilog` files (default: all files in `logs/`, or explicit paths), plus
   `--robot-type`.
2. Reads each WPILog (self-contained Python WPILOG reader; validate against WPILib DataLogTool
   output on a sample log; no new dependencies).
3. Filters to the logs matching the criteria above.
4. For each step/metric, collects the **one logged aggregate per capture run** from
   `SystemCheck/Steps/<StepName>/Metrics/<MetricName>/Value`. Sampling rate and in-run noise are
   already collapsed by the runtime aggregator; this keeps bounds driven by run-to-run variation.
5. Trims outlier runs (e.g. reject values beyond `k * MAD` from the median) and warns if removed,
   so one bad log does not widen the baseline or poison the min/max.
6. Computes bounds per metric:
   - With `n` nominal values, lower = `min(values) - margin`, upper = `max(values) + margin`.
   - `margin = max(MARGIN_FRACTION * (max - min), ABSOLUTE_FLOOR[metric])`
     (defaults: `MARGIN_FRACTION = 0.25`, absolute floors set per metric with units).
   - When enough runs exist (e.g. n ≥ 10), use percentile p05/p95 instead of raw min/max before
     adding margin, to reduce sensitivity to a single extreme run.
7. Writes **generated, committed Java**:
   `src/main/java/frc/robot/SystemCheck/SystemCheckBaselines.java`
   containing per-`RobotType` lookup tables of `MetricBaseline`, keyed by step + metric name.
   Includes a provenance header generated by the tool: generation timestamp, robot type filter,
   and the source log filenames used. Commit the file so the robot has compile-time-checked,
   zero-IO baselines at runtime.
8. Also writes a human-readable report to `docs/system-check-baselines.md` listing every metric's
   observed range, computed bounds, and sample count, so the PR that adds baselines is easy to
   review.

Generated-file handling mirrors `BuildConstants.java`: exclude
`SystemCheckBaselines.java` from spotless (build.gradle `spotless` java exclude) and regenerate
rather than hand-edit. Add a header comment warning `// GENERATED — do not edit; run
scripts/build_system_check_baselines.py`.

**Runtime lookup.** `SystemCheck` resolves bounds by
`Constants.getRobotType()` → step name → metric name. If a metric has no generated entry for the
current robot config, the step reports `SKIPPED` (with reason logged) rather than a guessed bound.
Never reuse CompBot bounds for PracticeBot/WoodBot/SIM.

**Re-baselining.** Re-run capture + script whenever hardware changes (motor, gear ratio, roller
material, mechanism rebuild) or bounds prove too tight/loose. Because bounds are generated from
logs and committed, the change is reviewable in git diff and traceable to the logs that produced
it. Stale baselines can be detected by comparing the recorded capture git SHA in the generated
file against recent hardware-change commits (manual review, not enforced in CI initially).

Alternative considered: loading baselines from a JSON file in `deploy/` at runtime. Rejected —
adds runtime file IO and a parse-failure mode; generated Java keeps baselines compile-time
checked and versioned with the code. (Revisit only if non-programmer retuning is needed.)

### 3. Fault classes the checks target

| Fault | Signal used | How baseline detects it |
|---|---|---|
| Motor disconnected / CAN drop | `connected` input (already wired by #545) | Hard fail regardless of motion (pre-flight, baseline-independent) |
| Motor connected but not driving | velocity stays near 0, stator current at idle level | Velocity below generated lower bound, current below generated band |
| Binding / jam / debris | stator current above band, velocity below band | Current above generated upper bound / velocity below lower bound |
| Belt/gear slip | position-controlled axes don't reach target | Final position outside generated bounds |
| Roller/tool free-spinning, no load | current below expected band while moving | Current under generated lower bound |
| Dead sensor | `sensorActivated` / `distanceMeters` unchanged when expected to change | Sensor state-change assertion plus distance bounds if captured |
| Brownout risk | supply current + voltage sag | Supply current above upper bound, voltage below lower bound |

Not covered by this plan: drivetrain characterization (separate swerve/vision check), vision
(Limelight health already handled per-camera; add only a connectivity check as a lightweight step).

---

## Checks to Implement (initial set)

All bounds for these come from the generated baseline file. `BR` = generated baseline range.

| Step | Actuation | Settle | Sample | Metrics checked |
|---|---|---|---|---|
| Intake pivot forward | `intakePivot.setPositionCommand(96.0)` | 0.8 s | 0.4 s | final position, mean stator current, connectivity |
| Intake pivot back | `setPositionCommand(0.0)` | 0.8 s | 0.4 s | final position, mean current |
| Intake roller forward | `intakeRoller.setVelocityCommand(3000.0)` | 0.7 s | 0.5 s | mean velocity, stator current |
| Intake roller reverse | `setDutyCycleCommand(-0.6)` | 0.5 s | 0.4 s | mean velocity (sign + magnitude BR), current |
| Indexer forward | `indexer.setDutyCycleCommand(0.2)` | 0.5 s | 0.5 s | mean velocity, current, sensor state logged |
| Indexer reverse | `setDutyCycleCommand(-0.2)` | 0.5 s | 0.5 s | mean velocity, current |
| Hood up | `hood.setPositionCommand(40.0)` | 0.8 s | 0.4 s | final position, current |
| Hood down | `setPositionCommand(0.0)` | 0.8 s | 0.4 s | final position, current |
| Flywheel spinup | `flywheel.setDutyCycleCommand(0.2)` (or hold RPM) | 1.0 s | 0.5 s | mean velocity, max stator current |
| Flywheel spin-down | `stop()` | 1.0 s | 0.5 s | final velocity near zero (confirms no short/stuck driver) |
| Flywheel kicker fwd/rev | duty ±0.2 | 0.4 s | 0.4 s | mean velocity, current |
| Hopper roller fwd/rev | duty ±0.2 | 0.5 s | 0.4 s | mean velocity, current |
| Hopper sensor | none (or `connected` read) | — | 0.2 s | `connected` true, distance in generated range |
| All subsystems connectivity | none | — | 0.2 s | every `connected` input true (pre-flight gate) |
| Drive connectivity | none | — | 0.2 s | all drivetrain device alerts clear |

Connectivity is evaluated as a **pre-flight gate** before any actuation; a step whose subsystem is
disconnected reports `FAIL` immediately with reason "disconnected" and no actuation. Connectivity
checks do not need baselines.

---

## File / Package Plan

```
src/main/java/frc/robot/SystemCheck/
├── SystemCheck.java                # Subsystem running the step sequence, owns sample accumulators
├── SystemCheckMode.java            # enum CAPTURE, CHECK
├── SystemCheckStep.java            # Record: name, actuation command, settle/sample, metrics
├── MetricCheck.java                # Record: name, unit, aggregation, DoubleSupplier
├── MetricOutcome.java              # measured value vs generated bounds -> PASS/FAIL/SKIPPED
├── StepOutcome.java                # step name + result + metric outcomes
├── SystemCheckResult.java          # enum PASS/FAIL/SKIPPED/ERROR + overall tally
├── SystemCheckBaselines.java       # GENERATED from nominal logs by the script (do not edit)
└── SystemCheckFactory.java         # builds the step list from subsystem references

scripts/
├── fetch_recent_logs.py            # existing — pulls .wpilog into logs/
└── build_system_check_baselines.py # new — WPILog -> SystemCheckBaselines.java + report
```

Modify:
- `RobotContainer.java`
  - Replace `runSystemsTest()` body with the `SystemCheck` run command (capture or check mode
    selectable in test mode); keep the method name so the existing `driverCont.back()` binding
    keeps working.
  - Construct `SystemCheck` with references to the subsystems (all configs already initialize
    every subsystem — reuse the same instances).
  - Keep test-mode independent bindings unchanged; `onTestEnable()` additionally calls
    `systemCheck.reset()`.
- `Robot.java`
  - Add `Logger.recordMetadata("RobotType", ...)` and per-run system check metadata.
- `build.gradle`
  - Exclude generated `SystemCheckBaselines.java` from spotless.
  - Optional: a `generateSystemCheckBaselines` task wrapping the script for convenience.
- `.gitignore` — ensure `logs/` stays untracked (already local-only; log inputs are not
  committed, only the generated Java + report).

Subsystem getters needed (add where absent): Flywheel (per-motor velocity/current/connected),
FlywheelKicker, Hood (position deg/current/connected), Indexer, IntakeRoller (per-motor arrays),
IntakePivot (position/current/connected), HopperRoller, HopperSensor (distance/activated/connected).
Prefer narrow getters over exposing the whole inputs object; do not change existing periodic logic.

---

## Logging & Reporting

- AdvantageKit keys:
  - `SystemCheck/Mode`, `SystemCheck/RobotType`
  - `SystemCheck/Overall/Result` (`PASS`/`FAIL`), `.../Completed` (bool), `.../FailedCount`
  - `SystemCheck/Steps/<StepName>/Result`, `.../MeasuredSeconds`
  - `SystemCheck/Steps/<StepName>/Metrics/<MetricName>/Value` (written in both modes — baseline
    input), plus `Min`, `Max`, `ExpectedMin`, `ExpectedMax`, `Outcome` in CHECK mode
- Driver Station feedback:
  - One `Alert` per failing step (`AlertType.kError`) with metric + measured value + expected
    band, e.g. `"Flywheel spinup: velocity 210 RPM not in [1800, 3200] RPM"`.
  - Clear all alerts at the start of each run.
- SmartDashboard: publish a single summary string (`"Flywheel spinup: PASS | ..."`) and a
  boolean `SystemCheckPassed`. Strings are built once per run, not per periodic cycle.
- Everything is in the WPILog, so a field fault can be traced after the match.

---

## Safety & Lifecycle Requirements

- Only runs in **test mode**; never in teleop/auto.
- **Timeout every step** and the whole sequence (`Commands.waitSeconds(TOTAL_TIMEOUT).deadlineFor(...)`).
- **Always stop actuators**: final command in the sequence is a stop-all command; also stop on
  interruption via `finallyDo`/end handler. Never rely on the next step to stop the previous
  actuator.
- `onDisable()` cancels the check and restores `ControlState.SUPERSTRUCTURE`/`IDLE` (already does
  the restore — ensure cancellation happens first).
- Guard inputs: NaN or infinite measurements produce `ERROR`/`FAIL` rather than passing
  (`!(value >= min && value <= max)` fails NaN correctly).
- Respect `ControlState`: the runner requires `INDEPENDENT` and aborts if the superstructure still
  owns the subsystems.
- `settle` windows are ignored so startup transients don't pollute the sample.

---

## SIM / Noop / Missing Hardware

- `RobotType.SIM`: physics does not match real baselines → metric checks `SKIPPED`; only structure
  and termination are exercised.
- Noop IOs (`*IONoop`): checks backed by Noop IO report `SKIPPED` with reason logged.
- WoodBot/PracticeBot: no generated baseline entries until capture runs are collected on those
  robots → `SKIPPED`, never borrow CompBot bounds.

---

## Testing (JUnit)

- Unit-test `MetricOutcome` aggregation (MEAN/MAX/MIN/FINAL), band comparison, NaN handling, and
  boundary inclusion.
- Unit-test the runner with fake IO implementations feeding scripted value sequences:
  - healthy motion → `PASS`
  - disconnected → `FAIL` before actuation
  - jammed (velocity 0, high current) → `FAIL`
  - free-spin (current below band) → `FAIL`
  - missing baseline entry for robot type → `SKIPPED`
  - NaN measurement → `ERROR`, not pass
  - timeout with never-changing values → terminates and reports `FAIL`
- Python tests for the baseline builder (`scripts/tests/` already exists):
  - fixture `.wpilog` files → expected extracted values and computed bounds
  - outlier trimming, percentile path, min-run-count threshold rejection
  - metadata filtering by robot type and `CAPTURE` mode
- Add a check that the committed `SystemCheckBaselines.java` matches the script output for the
  committed fixture logs (guards against hand-editing generated bounds).
- Keep existing `AutoChooserTest`; add `SystemCheckTest`.
- Simulation test (`AutomatedTestRobot`) should still pass with checks returning `SKIPPED`.

---

## Implementation Phases

1. **Framework + capture mode + connectivity gate** — records, `SystemCheck` runner, dual
   CAPTURE/CHECK mode, per-run metadata, logging, alerts, timeouts, stop-all, panel binding
   replacing `runSystemsTest()`. Verify in SIM that the sequence terminates and logs.
2. **Subsystem getters** — add narrow measurement accessors; no behavior change elsewhere.
3. **Baseline builder script** — WPILog reader, metadata/criteria filtering, statistics, generated
   `SystemCheckBaselines.java` + report; unit tests with fixture logs.
4. **Capture on CompBot** — run CAPTURE profile several times (vary battery/load), fetch logs with
   `fetch_recent_logs.py`, run the script, review report, commit generated baselines.
5. **CHECK mode evaluation** — enable bounds comparison, alerts, summary; validate on healthy
   robot (all PASS) and spot-check a fault (e.g. unplug one motor/belt) to confirm FAIL.
6. **Sensor + drivetrain checks** — HopperSensor sanity, drivetrain device health pre-check,
   optional drivetrain module velocity/current metrics added to capture profile.
7. **Repeat capture for other configs** — PracticeBot/WoodBot when available; docs for the
   capture → generate → check workflow.

---

## Open Questions / Risks

- **Log provenance & storage**: baseline inputs live in local `logs/`; decide whether to archive
  the specific capture logs (or a hash/manifest) somewhere durable so a baseline can be audited
  later, since generated Java only stores a summary.
- **Operating conditions**: battery voltage, ball load, and floor surface change currents/velocities.
  Capture runs must span realistic conditions so bounds are wide enough; the report should show
  spread and warn when spread suggests inconsistent capture conditions.
- **Min nominal runs**: proposed 5; whether to gate generation on more runs before allowing a
  metric's bounds to be emitted.
- **Hardware drift**: if a mechanism slowly degrades, eventual baselines may silently absorb the
  degradation if re-captured. Re-capture only from a verified-healthy robot, and consider a review
  step on baseline diffs.
- **Operator-driven sensor check**: verifying hopper sensor with a ball requires a human; decide
  whether the check prompts (`"Insert ball"`) or only validates `connected`/range.
- **Drivetrain coverage**: swerve modules are a likely failure point; a drivetrain check added to
  the capture profile may deserve an earlier phase than 6.
- **WPILog parsing in Python**: script uses a minimal WPILOG reader rather than a new dependency;
  verify it against DataLogTool output on a real log before relying on it.
