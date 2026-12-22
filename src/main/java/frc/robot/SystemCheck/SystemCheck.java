// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Runs a sequence of system check steps, samples telemetry, and evaluates each metric against
 * baselines generated from logs of known-good runs.
 *
 * <p>Two modes are supported:
 *
 * <ul>
 *   <li>{@link SystemCheckMode#CAPTURE} — runs the actuation profile and logs the measured value
 *       for every metric without evaluating bounds. Logs from capture runs on a healthy robot are
 *       the input to {@code scripts/build_system_check_baselines.py}.
 *   <li>{@link SystemCheckMode#CHECK} — evaluates each measurement against the generated baseline
 *       for the current robot type, raises Driver Station alerts for failures, and logs results.
 * </ul>
 *
 * <p>Every step has a bounded settle + sample duration and a guaranteed stop-all on completion and
 * interruption. Intended to be run only in test mode.
 */
public class SystemCheck {
  private static final String LOG_ROOT = "SystemCheck";
  private static final String STEPS_LOG_ROOT = LOG_ROOT + "/Steps/";
  private static final String NO_HARDWARE_REASON = "NoHardware";
  private static final String DISCONNECTED_REASON = "Disconnected";
  private static final String INTERRUPTED_REASON = "Interrupted";
  private static final String CAPTURE_REASON = "CaptureMode";
  private static final String NO_BASELINE_REASON = "NoBaseline";

  private final List<SystemCheckStep> steps;
  private final Set<Subsystem> requiredSubsystems;
  private final Alert[] stepAlerts;
  private final Runnable stopAll;
  private final Runnable stopBetweenSteps;
  private final Runnable finalStow;
  private final BaselineResolver baselines;
  private final DoubleSupplier clockSeconds;

  private final List<StepOutcome> lastOutcomes = new ArrayList<>();
  private SystemCheckMode activeMode = SystemCheckMode.CHECK;
  private int failedCount = 0;

  /**
   * Creates a system check.
   *
   * @param steps steps to run, in order
   * @param stopAll action that stops all actuated subsystems (also used between steps and on
   *     interrupt)
   * @param baselines resolver for generated baselines
   */
  public SystemCheck(List<SystemCheckStep> steps, Runnable stopAll, BaselineResolver baselines) {
    this(steps, stopAll, stopAll, () -> {}, baselines, Timer::getFPGATimestamp);
  }

  /**
   * Creates a system check with a final stow action run after a normal (non-interrupted) finish.
   *
   * @param steps steps to run, in order
   * @param stopAll action that stops all actuated subsystems (also used between steps and on
   *     interrupt)
   * @param finalStow action that parks position-controlled actuators at their resting setpoints;
   *     skipped on interruption so an interrupted run leaves only the stop-all state
   * @param baselines resolver for generated baselines
   */
  public SystemCheck(
      List<SystemCheckStep> steps,
      Runnable stopAll,
      Runnable finalStow,
      BaselineResolver baselines) {
    this(steps, stopAll, stopAll, finalStow, baselines, Timer::getFPGATimestamp);
  }

  /**
   * Creates a system check that uses a lighter stop action between steps.
   *
   * <p>Position-controlled axes can be left holding their last commanded setpoint between steps
   * (their next step re-commands them), while {@code stopAll} still cuts every actuator on
   * completion and on interruption.
   *
   * @param steps steps to run, in order
   * @param stopAll action that stops all actuated subsystems (run on completion and on interrupt)
   * @param stopBetweenSteps action that stops actuated subsystems after each step; may leave
   *     closed-loop position holds engaged
   * @param finalStow action that parks position-controlled actuators at their resting setpoints;
   *     skipped on interruption so an interrupted run leaves only the stop-all state
   * @param baselines resolver for generated baselines
   */
  public SystemCheck(
      List<SystemCheckStep> steps,
      Runnable stopAll,
      Runnable stopBetweenSteps,
      Runnable finalStow,
      BaselineResolver baselines) {
    this(steps, stopAll, stopBetweenSteps, finalStow, baselines, Timer::getFPGATimestamp);
  }

  /**
   * Creates a system check with an injectable clock (for tests).
   *
   * @param steps steps to run, in order
   * @param stopAll action that stops all actuated subsystems
   * @param baselines resolver for generated baselines
   * @param clockSeconds monotonic clock in seconds
   */
  SystemCheck(
      List<SystemCheckStep> steps,
      Runnable stopAll,
      BaselineResolver baselines,
      DoubleSupplier clockSeconds) {
    this(steps, stopAll, stopAll, () -> {}, baselines, clockSeconds);
  }

  SystemCheck(
      List<SystemCheckStep> steps,
      Runnable stopAll,
      Runnable finalStow,
      BaselineResolver baselines,
      DoubleSupplier clockSeconds) {
    this(steps, stopAll, stopAll, finalStow, baselines, clockSeconds);
  }

  SystemCheck(
      List<SystemCheckStep> steps,
      Runnable stopAll,
      Runnable stopBetweenSteps,
      Runnable finalStow,
      BaselineResolver baselines,
      DoubleSupplier clockSeconds) {
    this.steps = List.copyOf(steps);
    this.stopAll = stopAll;
    this.stopBetweenSteps = stopBetweenSteps;
    this.finalStow = finalStow;
    this.baselines = baselines;
    this.clockSeconds = clockSeconds;
    this.requiredSubsystems = collectSubsystems(this.steps);
    this.stepAlerts = new Alert[this.steps.size()];
    for (int i = 0; i < this.steps.size(); i++) {
      stepAlerts[i] =
          new Alert("System check failed: " + this.steps.get(i).name(), AlertType.kError);
    }
  }

  /**
   * Builds a command that runs every step in the given mode.
   *
   * <p>The command always stops all actuators on completion and on interruption. Every step is
   * bounded in time, so the command cannot run forever.
   *
   * <p>The returned command requires every subsystem actuated by the steps, so manual test-mode
   * bindings and a second system check run cannot be scheduled while a run is in flight. It is also
   * {@link InterruptionBehavior#kCancelIncoming}, so those conflicting commands are dropped instead
   * of interrupting the run mid-measurement; explicit cancellation (e.g. on disable) still stops
   * it.
   *
   * @param mode capture (log only) or check (evaluate baselines)
   * @return command that runs the full system check
   */
  public Command runAllCommand(SystemCheckMode mode) {
    List<Command> sequence = new ArrayList<>(steps.size() * 2 + 3);
    sequence.add(Commands.runOnce(() -> beginRun(mode)));
    for (int i = 0; i < steps.size(); i++) {
      sequence.add(new StepCommand(steps.get(i), i, mode));
      sequence.add(Commands.runOnce(stopBetweenSteps));
    }
    sequence.add(Commands.runOnce(this::finishRun));
    Command group = new SequentialCommandGroup(sequence.toArray(new Command[0]));
    group.addRequirements(requiredSubsystems);
    Command runner =
        group.finallyDo(
            interrupted -> {
              stopAll.run();
              if (interrupted) {
                Logger.recordOutput(LOG_ROOT + "/Overall/Completed", false);
              } else {
                finalStow.run();
              }
            });
    return runner.withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
  }

  private static Set<Subsystem> collectSubsystems(List<SystemCheckStep> steps) {
    Set<Subsystem> subsystems = new LinkedHashSet<>();
    for (SystemCheckStep step : steps) {
      if (step.subsystem() != null) {
        subsystems.add(step.subsystem());
      }
    }
    return Collections.unmodifiableSet(subsystems);
  }

  /** Returns the outcomes of the most recent run's completed steps. */
  List<StepOutcome> getLastOutcomes() {
    return List.copyOf(lastOutcomes);
  }

  /** Returns the configured steps (for tests). */
  List<SystemCheckStep> steps() {
    return steps;
  }

  /** Creates a single step command (for tests). */
  Command createStepCommand(SystemCheckStep step, int stepIndex, SystemCheckMode mode) {
    return new StepCommand(step, stepIndex, mode);
  }

  private void beginRun(SystemCheckMode mode) {
    activeMode = mode;
    failedCount = 0;
    lastOutcomes.clear();
    for (Alert alert : stepAlerts) {
      alert.set(false);
    }
    Logger.recordOutput(LOG_ROOT + "/Mode", mode.name());
    Logger.recordOutput(LOG_ROOT + "/RobotType", Constants.getRobotType().name());
    Logger.recordOutput(
        LOG_ROOT + "/RunId", Long.toString(Math.round(Logger.getTimestamp() / 1.0e6)));
    Logger.recordOutput(LOG_ROOT + "/Overall/Completed", false);
    Logger.recordOutput(LOG_ROOT + "/Overall/Result", SystemCheckResult.SKIPPED.name());
    Logger.recordOutput(LOG_ROOT + "/Overall/FailedCount", 0);
  }

  private void finishRun() {
    List<SystemCheckResult> results = new ArrayList<>(lastOutcomes.size());
    for (StepOutcome outcome : lastOutcomes) {
      results.add(outcome.result());
    }
    SystemCheckResult overall =
        activeMode == SystemCheckMode.CAPTURE
            ? SystemCheckResult.SKIPPED
            : SystemCheckResult.combineSteps(results);
    // A run only produced evidence when at least one step was actually evaluated. With no
    // hardware, no baselines, or a CAPTURE run, every step is SKIPPED and the run is inconclusive;
    // publishing Passed=false there would read as a failure on the driver station.
    boolean evaluated = overall != SystemCheckResult.SKIPPED;
    Logger.recordOutput(LOG_ROOT + "/Overall/Completed", true);
    Logger.recordOutput(LOG_ROOT + "/Overall/Result", overall.name());
    Logger.recordOutput(LOG_ROOT + "/Overall/Evaluated", evaluated);
    Logger.recordOutput(LOG_ROOT + "/Overall/FailedCount", failedCount);
    SmartDashboard.putString("SystemCheck/Result", overall.name());
    if (activeMode == SystemCheckMode.CHECK && evaluated) {
      SmartDashboard.putBoolean("SystemCheck/Passed", overall == SystemCheckResult.PASS);
    }
    SmartDashboard.putString("SystemCheck/Summary", buildSummary());
  }

  private String buildSummary() {
    StringBuilder builder = new StringBuilder();
    for (int i = 0; i < lastOutcomes.size(); i++) {
      StepOutcome outcome = lastOutcomes.get(i);
      if (i > 0) {
        builder.append(" | ");
      }
      builder.append(outcome.stepName()).append(": ").append(outcome.result());
      if (!outcome.reason().isEmpty()) {
        builder.append(" (").append(outcome.reason()).append(')');
      }
    }
    return builder.toString();
  }

  private void recordOutcome(int stepIndex, StepOutcome outcome) {
    lastOutcomes.add(outcome);
    if (outcome.result() == SystemCheckResult.FAIL || outcome.result() == SystemCheckResult.ERROR) {
      failedCount++;
    }
    if (activeMode == SystemCheckMode.CHECK) {
      Alert alert = stepAlerts[stepIndex];
      boolean failed =
          outcome.result() == SystemCheckResult.FAIL || outcome.result() == SystemCheckResult.ERROR;
      if (failed) {
        alert.setText("System check failed: " + outcome.stepName() + " - " + outcome.reason());
      }
      alert.set(failed);
    }
  }

  /** Runs one step: starts actuation, waits out settle, samples, stops, and evaluates. */
  private final class StepCommand extends Command {
    private final SystemCheckStep step;
    private final int stepIndex;
    private final SystemCheckMode mode;
    private final StepAccumulator accumulator;

    private double startTimeSeconds;
    private double elapsedSeconds;
    private Command activeCommand;

    private StepCommand(SystemCheckStep step, int stepIndex, SystemCheckMode mode) {
      this.step = step;
      this.stepIndex = stepIndex;
      this.mode = mode;
      this.accumulator = new StepAccumulator(step.metrics().size());
    }

    @Override
    public void initialize() {
      accumulator.reset();
      startTimeSeconds = clockSeconds.getAsDouble();
      elapsedSeconds = 0.0;
      activeCommand = null;
      if (!isConnected()) {
        return;
      }
      Command command = step.actuation().get();
      if (command != null) {
        activeCommand = command;
        // Driven directly instead of through the CommandScheduler: the enclosing check command
        // already holds this step's subsystem requirement, so scheduling the actuation command
        // through the scheduler would conflict with it and never start.
        activeCommand.initialize();
      }
    }

    /**
     * Returns whether the step's hardware is present and reporting itself connected.
     *
     * <p>Re-read every cycle rather than latched at step start, so a device that drops out mid-step
     * ends the step as a disconnect instead of silently finishing with stale readings.
     *
     * @return true when actuation and sampling are valid
     */
    private boolean isConnected() {
      return step.hardwarePresent() && step.connected().getAsBoolean();
    }

    @Override
    public void execute() {
      elapsedSeconds = clockSeconds.getAsDouble() - startTimeSeconds;
      if (!isConnected()) {
        return;
      }
      if (activeCommand != null) {
        activeCommand.execute();
        if (activeCommand.isFinished()) {
          activeCommand.end(false);
          activeCommand = null;
        }
      }
      double sampleStart = step.settleSeconds();
      double sampleEnd = step.settleSeconds() + step.sampleSeconds();
      if (elapsedSeconds < sampleStart || elapsedSeconds > sampleEnd) {
        return;
      }
      List<MetricCheck> metrics = step.metrics();
      for (int i = 0; i < metrics.size(); i++) {
        accumulator.add(i, metrics.get(i).measurement().getAsDouble());
      }
    }

    @Override
    public boolean isFinished() {
      if (!isConnected()) {
        return true;
      }
      return elapsedSeconds >= step.settleSeconds() + step.sampleSeconds();
    }

    @Override
    public void end(boolean interrupted) {
      if (activeCommand != null) {
        activeCommand.end(true);
        activeCommand = null;
      }
      StepOutcome outcome = evaluate(interrupted);
      logOutcome(outcome, hasValidSamples(interrupted));
      recordOutcome(stepIndex, outcome);
    }

    /**
     * Returns whether the sample window produced readings worth logging as a baseline sample.
     *
     * @param interrupted whether the step was interrupted
     * @return true when the step ran its full window with the hardware still connected
     */
    private boolean hasValidSamples(boolean interrupted) {
      return !interrupted && isConnected();
    }

    private StepOutcome evaluate(boolean interrupted) {
      if (!step.hardwarePresent()) {
        return skippedStep(NO_HARDWARE_REASON);
      }
      if (!isConnected()) {
        return skippedStep(DISCONNECTED_REASON, SystemCheckResult.FAIL);
      }
      if (interrupted) {
        return skippedStep(INTERRUPTED_REASON);
      }

      List<MetricCheck> metrics = step.metrics();
      List<MetricOutcome> outcomes = new ArrayList<>(metrics.size());
      for (int i = 0; i < metrics.size(); i++) {
        MetricCheck check = metrics.get(i);
        double value = accumulator.value(i, check.aggregation());
        if (mode == SystemCheckMode.CAPTURE) {
          outcomes.add(
              new MetricOutcome(
                  check.name(),
                  check.unit(),
                  check.aggregation(),
                  value,
                  Double.NaN,
                  Double.NaN,
                  SystemCheckResult.SKIPPED,
                  CAPTURE_REASON));
        } else {
          MetricBaseline baseline = baselines.resolve(step.name(), check.name());
          outcomes.add(MetricOutcome.evaluate(check, value, baseline));
        }
      }
      SystemCheckResult result = SystemCheckResult.combineMetrics(outcomes);
      String reason = stepReason(outcomes, result);
      return new StepOutcome(step.name(), result, reason, outcomes);
    }

    private StepOutcome skippedStep(String reason) {
      return skippedStep(reason, SystemCheckResult.SKIPPED);
    }

    private StepOutcome skippedStep(String reason, SystemCheckResult result) {
      List<MetricOutcome> outcomes = new ArrayList<>(step.metrics().size());
      for (MetricCheck check : step.metrics()) {
        outcomes.add(
            new MetricOutcome(
                check.name(),
                check.unit(),
                check.aggregation(),
                Double.NaN,
                Double.NaN,
                Double.NaN,
                SystemCheckResult.SKIPPED,
                reason));
      }
      return new StepOutcome(step.name(), result, reason, outcomes);
    }

    private String stepReason(List<MetricOutcome> outcomes, SystemCheckResult result) {
      if (result == SystemCheckResult.PASS) {
        return "";
      }
      StringBuilder builder = new StringBuilder();
      int added = 0;
      for (MetricOutcome outcome : outcomes) {
        if (outcome.reason().isEmpty()) {
          continue;
        }
        if (added > 0) {
          builder.append("; ");
        }
        builder.append(outcome.metricName()).append(": ").append(outcome.reason());
        added++;
      }
      if (builder.length() == 0 && result == SystemCheckResult.SKIPPED) {
        return NO_BASELINE_REASON;
      }
      return builder.toString();
    }

    private void logOutcome(StepOutcome outcome, boolean hasSamples) {
      String base = STEPS_LOG_ROOT + step.name();
      Logger.recordOutput(base + "/Result", outcome.result().name());
      Logger.recordOutput(base + "/Reason", outcome.reason());
      List<MetricOutcome> outcomes = outcome.metrics();
      for (int i = 0; i < outcomes.size(); i++) {
        MetricOutcome metricOutcome = outcomes.get(i);
        String metricBase = base + "/Metrics/" + metricOutcome.metricName();
        if (hasSamples) {
          Logger.recordOutput(metricBase + "/Value", metricOutcome.measuredValue());
        }
        if (mode == SystemCheckMode.CHECK) {
          Logger.recordOutput(metricBase + "/ExpectedMin", metricOutcome.expectedMin());
          Logger.recordOutput(metricBase + "/ExpectedMax", metricOutcome.expectedMax());
          Logger.recordOutput(metricBase + "/Outcome", metricOutcome.result().name());
          Logger.recordOutput(metricBase + "/Reason", metricOutcome.reason());
        }
      }
    }
  }
}
