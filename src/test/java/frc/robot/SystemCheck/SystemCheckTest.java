// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class SystemCheckTest {

  private static final double STEP_SETTLE_SECONDS = 0.2;
  private static final double STEP_SAMPLE_SECONDS = 0.2;
  private static final double LOOP_SECONDS = 0.02;
  private static final double MEASURED_PASS = 1000.0;
  private static final double MEASURED_FAIL = 100.0;
  private static final MetricBaseline BASELINE = new MetricBaseline(900.0, 1100.0);
  private static final int MAX_LOOPS = 200;

  /** Simple mutable clock for driving commands deterministically in tests. */
  private static final class FakeClock {
    private double seconds = 0.0;

    double get() {
      return seconds;
    }

    void advance(double deltaSeconds) {
      seconds += deltaSeconds;
    }
  }

  private static SystemCheckStep simpleStep(
      String name, double measuredValue, boolean connected, boolean hardwarePresent) {
    MetricCheck check = new MetricCheck("Value", "unit", Aggregation.MEAN, () -> measuredValue);
    return new SystemCheckStep(
        name,
        () -> null,
        STEP_SETTLE_SECONDS,
        STEP_SAMPLE_SECONDS,
        List.of(check),
        () -> connected,
        hardwarePresent,
        null);
  }

  private static SystemCheckStep stepWithActuation(
      Command actuation, Subsystem subsystem, boolean hardwarePresent) {
    MetricCheck check = new MetricCheck("Value", "unit", Aggregation.MEAN, () -> MEASURED_PASS);
    return new SystemCheckStep(
        "TestStep",
        () -> actuation,
        STEP_SETTLE_SECONDS,
        STEP_SAMPLE_SECONDS,
        List.of(check),
        () -> true,
        hardwarePresent,
        subsystem);
  }

  /**
   * Drives a single step command manually without the CommandScheduler (the scheduler cancels
   * commands when the Driver Station reports disabled, which is the case in unit tests).
   */
  private static List<StepOutcome> runSingleStep(
      SystemCheck systemCheck, FakeClock clock, SystemCheckMode mode) {
    Command command = systemCheck.createStepCommand(systemCheck.steps().get(0), 0, mode);
    command.initialize();
    int loops = 0;
    while (!command.isFinished() && loops < MAX_LOOPS) {
      clock.advance(LOOP_SECONDS);
      command.execute();
      loops++;
    }
    assertTrue(command.isFinished(), "Step command did not terminate");
    command.end(false);
    return systemCheck.getLastOutcomes();
  }

  private static SystemCheck createCheck(
      SystemCheckStep step, FakeClock clock, BaselineResolver resolver) {
    return new SystemCheck(List.of(step), () -> {}, resolver, clock::get);
  }

  @Test
  void passesWhenMeasurementWithinBaseline() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_PASS, true, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.PASS, outcomes.get(0).result());
  }

  @Test
  void failsWhenMeasurementOutsideBaseline() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_FAIL, true, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.FAIL, outcomes.get(0).result());
    assertEquals(SystemCheckResult.FAIL, outcomes.get(0).metrics().get(0).result());
  }

  @Test
  void skipsWhenNoBaselineExists() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_PASS, true, true), clock, (s, m) -> null);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).result());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).metrics().get(0).result());
  }

  @Test
  void failsImmediatelyWhenDisconnected() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_PASS, false, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.FAIL, outcomes.get(0).result());
    assertEquals("Disconnected", outcomes.get(0).reason());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).metrics().get(0).result());
  }

  @Test
  void failsWhenDeviceDisconnectsMidStep() {
    FakeClock clock = new FakeClock();
    boolean[] connected = {true};
    MetricCheck check = new MetricCheck("Value", "unit", Aggregation.MEAN, () -> MEASURED_PASS);
    SystemCheckStep step =
        new SystemCheckStep(
            "DropStep",
            () -> null,
            STEP_SETTLE_SECONDS,
            STEP_SAMPLE_SECONDS,
            List.of(check),
            () -> connected[0],
            true,
            null);
    SystemCheck systemCheck = createCheck(step, clock, (s, m) -> BASELINE);

    Command command =
        systemCheck.createStepCommand(systemCheck.steps().get(0), 0, SystemCheckMode.CHECK);
    command.initialize();
    clock.advance(LOOP_SECONDS);
    command.execute();
    connected[0] = false;
    clock.advance(LOOP_SECONDS);
    command.execute();

    assertTrue(command.isFinished(), "Step must end as soon as the device disconnects");
    command.end(false);

    List<StepOutcome> outcomes = systemCheck.getLastOutcomes();
    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.FAIL, outcomes.get(0).result());
    assertEquals("Disconnected", outcomes.get(0).reason());
  }

  @Test
  void skipsWhenHardwareNotPresent() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_PASS, true, false), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).result());
    assertEquals("NoHardware", outcomes.get(0).reason());
  }

  @Test
  void errorsOnNanMeasurement() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", Double.NaN, true, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.ERROR, outcomes.get(0).result());
    assertEquals(SystemCheckResult.ERROR, outcomes.get(0).metrics().get(0).result());
  }

  @Test
  void captureModeDoesNotEvaluateBaselines() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_FAIL, true, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CAPTURE);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).result());
    assertTrue(outcomes.get(0).reason().contains("CaptureMode"));
  }

  @Test
  void interruptedStepReportsSkipped() {
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(simpleStep("TestStep", MEASURED_PASS, true, true), clock, (s, m) -> BASELINE);
    Command command = check.createStepCommand(check.steps().get(0), 0, SystemCheckMode.CHECK);
    command.initialize();
    clock.advance(LOOP_SECONDS);
    command.execute();
    command.end(true);

    List<StepOutcome> outcomes = check.getLastOutcomes();
    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).result());
    assertEquals("Interrupted", outcomes.get(0).reason());
  }

  @Test
  void accumulationAggregatesCorrectly() {
    StepAccumulator accumulator = new StepAccumulator(4);
    accumulator.add(0, 10.0);
    accumulator.add(0, 20.0);
    accumulator.add(0, 30.0);
    accumulator.add(1, 5.0);
    accumulator.add(1, 15.0);
    accumulator.add(1, 1.0);
    accumulator.add(2, 5.0);
    accumulator.add(2, -3.0);
    accumulator.add(2, 7.0);
    accumulator.add(3, 1.0);
    accumulator.add(3, 4.0);

    assertEquals(20.0, accumulator.value(0, Aggregation.MEAN), 1e-9);
    assertEquals(15.0, accumulator.value(1, Aggregation.MAX), 1e-9);
    assertEquals(-3.0, accumulator.value(2, Aggregation.MIN), 1e-9);
    assertEquals(4.0, accumulator.value(3, Aggregation.FINAL), 1e-9);

    accumulator.reset();
    assertTrue(Double.isNaN(accumulator.value(0, Aggregation.MEAN)));
  }

  @Test
  void nanSampleInvalidatesMetric() {
    StepAccumulator accumulator = new StepAccumulator(1);
    accumulator.add(0, 10.0);
    accumulator.add(0, Double.NaN);
    assertTrue(Double.isNaN(accumulator.value(0, Aggregation.MEAN)));
    assertTrue(Double.isNaN(accumulator.value(0, Aggregation.MAX)));
    assertTrue(Double.isNaN(accumulator.value(0, Aggregation.FINAL)));
  }

  @Test
  void metricOutcomeHandlesBoundsAndInvalidValues() {
    MetricCheck metric = new MetricCheck("Metric", "RPM", Aggregation.MEAN, () -> 0.0);

    assertEquals(SystemCheckResult.PASS, MetricOutcome.evaluate(metric, 900.0, BASELINE).result());
    assertEquals(SystemCheckResult.PASS, MetricOutcome.evaluate(metric, 1100.0, BASELINE).result());
    assertEquals(SystemCheckResult.FAIL, MetricOutcome.evaluate(metric, 1100.1, BASELINE).result());
    assertEquals(
        SystemCheckResult.ERROR, MetricOutcome.evaluate(metric, Double.NaN, BASELINE).result());
    assertEquals(
        SystemCheckResult.ERROR,
        MetricOutcome.evaluate(metric, Double.POSITIVE_INFINITY, BASELINE).result());
    assertEquals(SystemCheckResult.SKIPPED, MetricOutcome.evaluate(metric, 1000.0, null).result());
    // Invalid measurements are reported as ERROR even when no baseline exists.
    assertEquals(
        SystemCheckResult.ERROR, MetricOutcome.evaluate(metric, Double.NaN, null).result());
    assertEquals(
        SystemCheckResult.ERROR,
        MetricOutcome.evaluate(metric, Double.NEGATIVE_INFINITY, null).result());
  }

  @Test
  void metricBaselineRejectsInvalidBounds() {
    assertThrows(IllegalArgumentException.class, () -> new MetricBaseline(10.0, 5.0));
    assertThrows(IllegalArgumentException.class, () -> new MetricBaseline(Double.NaN, 5.0));
  }

  @Test
  void resultCombinationPrecedence() {
    assertEquals(
        SystemCheckResult.ERROR,
        SystemCheckResult.combineSteps(
            List.of(SystemCheckResult.PASS, SystemCheckResult.FAIL, SystemCheckResult.ERROR)));
    assertEquals(
        SystemCheckResult.FAIL,
        SystemCheckResult.combineSteps(
            List.of(SystemCheckResult.PASS, SystemCheckResult.FAIL, SystemCheckResult.SKIPPED)));
    assertEquals(
        SystemCheckResult.SKIPPED,
        SystemCheckResult.combineSteps(List.of(SystemCheckResult.PASS, SystemCheckResult.SKIPPED)));
    assertEquals(
        SystemCheckResult.SKIPPED,
        SystemCheckResult.combineSteps(
            List.of(SystemCheckResult.SKIPPED, SystemCheckResult.SKIPPED)));
  }

  @Test
  void partialBaselineStepReportsSkipped() {
    MetricCheck passing = new MetricCheck("Passing", "unit", Aggregation.MEAN, () -> MEASURED_PASS);
    MetricCheck missing = new MetricCheck("Missing", "unit", Aggregation.MEAN, () -> MEASURED_PASS);
    SystemCheckStep step =
        new SystemCheckStep(
            "PartialStep",
            () -> null,
            STEP_SETTLE_SECONDS,
            STEP_SAMPLE_SECONDS,
            List.of(passing, missing),
            () -> true,
            true,
            null);
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(
            step, clock, (stepName, metricName) -> "Passing".equals(metricName) ? BASELINE : null);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals(1, outcomes.size());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).result());
    assertEquals(SystemCheckResult.PASS, outcomes.get(0).metrics().get(0).result());
    assertEquals(SystemCheckResult.SKIPPED, outcomes.get(0).metrics().get(1).result());
  }

  @Test
  void runAllCommandRequiresStepSubsystemsAndDropsIncomingInterrupts() {
    Subsystem subsystem = new SubsystemBase() {};
    SystemCheck check =
        new SystemCheck(
            List.of(stepWithActuation(null, subsystem, true)),
            () -> {},
            (s, m) -> BASELINE,
            () -> 0.0);

    Command command = check.runAllCommand(SystemCheckMode.CHECK);

    assertTrue(command.getRequirements().contains(subsystem));
    assertEquals(InterruptionBehavior.kCancelIncoming, command.getInterruptionBehavior());
  }

  @Test
  void stepDrivesActuationCommandLifecycle() {
    List<String> events = new ArrayList<>();
    Command actuation =
        new Command() {
          @Override
          public void initialize() {
            events.add("init");
          }

          @Override
          public void execute() {
            events.add("exec");
          }

          @Override
          public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
          }

          @Override
          public boolean isFinished() {
            return false;
          }
        };
    FakeClock clock = new FakeClock();
    SystemCheck check =
        createCheck(stepWithActuation(actuation, null, true), clock, (s, m) -> BASELINE);

    List<StepOutcome> outcomes = runSingleStep(check, clock, SystemCheckMode.CHECK);

    assertEquals("init", events.get(0));
    assertTrue(events.contains("exec"));
    assertEquals("interrupted", events.get(events.size() - 1));
    assertEquals(SystemCheckResult.PASS, outcomes.get(0).result());
  }

  @Test
  void stepRejectsInvalidTiming() {
    MetricCheck check = new MetricCheck("Value", "unit", Aggregation.MEAN, () -> 0.0);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SystemCheckStep(
                "Bad", () -> null, -1.0, 1.0, List.of(check), () -> true, true, null));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SystemCheckStep(
                "Bad", () -> null, 0.0, 0.0, List.of(check), () -> true, true, null));
  }
}
