// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Constants;
import frc.robot.subsystems.HopperRoller.HopperRoller;
import frc.robot.subsystems.HopperSensor.HopperSensor;
import frc.robot.subsystems.Indexer.Indexer;
import frc.robot.subsystems.Intake.IntakePivot.IntakePivot;
import frc.robot.subsystems.Intake.IntakeRoller.IntakeRoller;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.FlywheelKicker.FlywheelKicker;
import frc.robot.subsystems.Shooter.Hood.Hood;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Builds the system check step list and stop-all action for a robot configuration. */
public final class SystemCheckFactory {
  // Actuation setpoints / outputs used by the check profile
  private static final double INTAKE_PIVOT_DEPLOYED_DEGREES = 96.0;
  private static final double INTAKE_PIVOT_STOWED_DEGREES = 0.0;
  private static final double INTAKE_ROLLER_TEST_VELOCITY_RPM = 3000.0;
  private static final double INTAKE_ROLLER_REVERSE_DUTY_CYCLE = -0.6;
  private static final double HOOD_TEST_UP_DEGREES = 40.0;
  private static final double HOOD_TEST_DOWN_DEGREES = 0.0;
  private static final double TEST_FORWARD_DUTY_CYCLE = 0.2;
  private static final double TEST_REVERSE_DUTY_CYCLE = -0.2;
  private static final double TEST_STOP_DUTY_CYCLE = 0.0;

  // Step timing
  private static final double PIVOT_SETTLE_SECONDS = 0.8;
  private static final double PIVOT_SAMPLE_SECONDS = 0.4;
  private static final double ROLLER_VELOCITY_SETTLE_SECONDS = 0.7;
  private static final double ROLLER_SAMPLE_SECONDS = 0.5;
  private static final double DUTY_SETTLE_SECONDS = 0.5;
  private static final double DUTY_SAMPLE_SECONDS = 0.5;
  private static final double HOOD_SETTLE_SECONDS = 0.8;
  private static final double HOOD_SAMPLE_SECONDS = 0.4;
  private static final double FLYWHEEL_SETTLE_SECONDS = 1.0;
  private static final double FLYWHEEL_SAMPLE_SECONDS = 0.5;
  private static final double FLYWHEEL_SPINDOWN_SETTLE_SECONDS = 1.0;
  private static final double FLYWHEEL_SPINDOWN_SAMPLE_SECONDS = 0.5;
  private static final double KICKER_SETTLE_SECONDS = 0.4;
  private static final double KICKER_SAMPLE_SECONDS = 0.4;
  private static final double HOPPER_ROLLER_SETTLE_SECONDS = 0.5;
  private static final double HOPPER_ROLLER_SAMPLE_SECONDS = 0.4;
  private static final double SENSOR_SETTLE_SECONDS = 0.0;
  private static final double SENSOR_SAMPLE_SECONDS = 0.2;

  // Metric names (suffix denotes units; the baseline builder uses the suffix for margins)
  private static final String POSITION_DEGREES = "PositionDegrees";
  private static final String DISTANCE_METERS = "DistanceMeters";
  private static final String VELOCITY_RPM = "VelocityRpm";
  private static final String VELOCITY_MOTOR_0_RPM = "VelocityMotor0Rpm";
  private static final String VELOCITY_MOTOR_1_RPM = "VelocityMotor1Rpm";
  private static final String STATOR_CURRENT_AMPS = "StatorCurrentAmps";
  private static final String STATOR_CURRENT_MOTOR_0_AMPS = "StatorCurrentMotor0Amps";
  private static final String STATOR_CURRENT_MOTOR_1_AMPS = "StatorCurrentMotor1Amps";

  private static final String DEGREES_UNIT = "deg";
  private static final String METERS_UNIT = "m";
  private static final String RPM_UNIT = "RPM";
  private static final String AMPS_UNIT = "A";

  private SystemCheckFactory() {}

  /**
   * Creates a system check wired to the given subsystems and the generated baselines for the
   * current {@link Constants#getRobotType()}.
   *
   * @return configured system check
   */
  public static SystemCheck create(
      IntakeRoller intakeRoller,
      Indexer indexer,
      FlywheelKicker flywheelKicker,
      Flywheel flywheel,
      Hood hood,
      IntakePivot intakePivot,
      HopperRoller hopperRoller,
      HopperSensor hopperSensor) {
    List<SystemCheckStep> steps =
        createSteps(
            intakeRoller,
            indexer,
            flywheelKicker,
            flywheel,
            hood,
            intakePivot,
            hopperRoller,
            hopperSensor);
    // Between steps, cut power to the continuously driven mechanisms. Position-controlled axes
    // (pivot, hood) keep holding their last commanded MotionMagic setpoint until their next step
    // re-commands them; dropping them to zero duty would release closed-loop hold in the gap.
    Runnable stopBetweenSteps =
        () -> {
          intakeRoller.stop();
          indexer.stop();
          flywheelKicker.stop();
          flywheel.stop();
          hopperRoller.stop();
        };
    // Full stop used on completion and interruption: cuts every actuator including the position
    // controllers.
    Runnable stopAll =
        () -> {
          stopBetweenSteps.run();
          hood.stop();
          intakePivot.stop();
        };
    // Restore the resting posture the original systems test ended in: pivot stowed and hood down,
    // held by their position controllers rather than left at zero duty.
    Runnable finalStow =
        () -> {
          intakePivot.setPosition(INTAKE_PIVOT_STOWED_DEGREES);
          hood.setPositionSmooth(HOOD_TEST_DOWN_DEGREES);
        };
    return new SystemCheck(
        steps,
        stopAll,
        stopBetweenSteps,
        finalStow,
        (stepName, metricName) ->
            SystemCheckBaselines.get(Constants.getRobotType(), stepName, metricName));
  }

  /**
   * Builds the ordered step list for the system check profile.
   *
   * @return ordered steps
   */
  static List<SystemCheckStep> createSteps(
      IntakeRoller intakeRoller,
      Indexer indexer,
      FlywheelKicker flywheelKicker,
      Flywheel flywheel,
      Hood hood,
      IntakePivot intakePivot,
      HopperRoller hopperRoller,
      HopperSensor hopperSensor) {
    // Connectivity gating is only available for subsystems whose IO layer exposes a `connected`
    // flag (CTRE-based: Flywheel, Hood, IntakePivot, HopperSensor). The REV Spark-backed subsystems
    // (IntakeRoller, Indexer, FlywheelKicker, HopperRoller) expose no per-device CAN status, so
    // their steps report as connected and rely on the velocity/current baselines to catch a dead
    // motor. Until baselines exist for those metrics the step is SKIPPED, never PASS.
    BooleanSupplier connectivityUnavailable = () -> true;
    return List.of(
        step(
            "IntakePivotDeploy",
            () -> intakePivot.setPositionCommand(() -> INTAKE_PIVOT_DEPLOYED_DEGREES),
            intakePivot,
            PIVOT_SETTLE_SECONDS,
            PIVOT_SAMPLE_SECONDS,
            List.of(
                metric(
                    POSITION_DEGREES,
                    DEGREES_UNIT,
                    Aggregation.FINAL,
                    intakePivot::getPositionDegrees),
                metric(
                    STATOR_CURRENT_AMPS,
                    AMPS_UNIT,
                    Aggregation.MEAN,
                    intakePivot::getStatorCurrentAmps)),
            intakePivot::isConnected,
            intakePivot.hasHardware()),
        step(
            "IntakePivotStow",
            () -> intakePivot.setPositionCommand(() -> INTAKE_PIVOT_STOWED_DEGREES),
            intakePivot,
            PIVOT_SETTLE_SECONDS,
            PIVOT_SAMPLE_SECONDS,
            List.of(
                metric(
                    POSITION_DEGREES,
                    DEGREES_UNIT,
                    Aggregation.FINAL,
                    intakePivot::getPositionDegrees),
                metric(
                    STATOR_CURRENT_AMPS,
                    AMPS_UNIT,
                    Aggregation.MEAN,
                    intakePivot::getStatorCurrentAmps)),
            intakePivot::isConnected,
            intakePivot.hasHardware()),
        step(
            "IntakeRollerForward",
            () -> intakeRoller.setVelocityCommand(INTAKE_ROLLER_TEST_VELOCITY_RPM),
            intakeRoller,
            ROLLER_VELOCITY_SETTLE_SECONDS,
            ROLLER_SAMPLE_SECONDS,
            intakeRollerMetrics(intakeRoller),
            connectivityUnavailable,
            intakeRoller.hasHardware()),
        step(
            "IntakeRollerReverse",
            () -> intakeRoller.setDutyCycleCommand(INTAKE_ROLLER_REVERSE_DUTY_CYCLE),
            intakeRoller,
            DUTY_SETTLE_SECONDS,
            DUTY_SAMPLE_SECONDS,
            intakeRollerMetrics(intakeRoller),
            connectivityUnavailable,
            intakeRoller.hasHardware()),
        step(
            "IndexerForward",
            () -> indexer.setDutyCycleCommand(TEST_FORWARD_DUTY_CYCLE),
            indexer,
            DUTY_SETTLE_SECONDS,
            DUTY_SAMPLE_SECONDS,
            singleMotorMetrics(indexer::getVelocityRpm, indexer::getStatorCurrentAmps),
            connectivityUnavailable,
            indexer.hasHardware()),
        step(
            "IndexerReverse",
            () -> indexer.setDutyCycleCommand(TEST_REVERSE_DUTY_CYCLE),
            indexer,
            DUTY_SETTLE_SECONDS,
            DUTY_SAMPLE_SECONDS,
            singleMotorMetrics(indexer::getVelocityRpm, indexer::getStatorCurrentAmps),
            connectivityUnavailable,
            indexer.hasHardware()),
        step(
            "HoodUp",
            () -> hood.setPositionCommand(HOOD_TEST_UP_DEGREES),
            hood,
            HOOD_SETTLE_SECONDS,
            HOOD_SAMPLE_SECONDS,
            List.of(
                metric(POSITION_DEGREES, DEGREES_UNIT, Aggregation.FINAL, hood::getPosition),
                metric(
                    STATOR_CURRENT_AMPS, AMPS_UNIT, Aggregation.MEAN, hood::getStatorCurrentAmps)),
            hood::isConnected,
            hood.hasHardware()),
        step(
            "HoodDown",
            () -> hood.setPositionCommand(HOOD_TEST_DOWN_DEGREES),
            hood,
            HOOD_SETTLE_SECONDS,
            HOOD_SAMPLE_SECONDS,
            List.of(
                metric(POSITION_DEGREES, DEGREES_UNIT, Aggregation.FINAL, hood::getPosition),
                metric(
                    STATOR_CURRENT_AMPS, AMPS_UNIT, Aggregation.MEAN, hood::getStatorCurrentAmps)),
            hood::isConnected,
            hood.hasHardware()),
        step(
            "FlywheelSpinup",
            () -> flywheel.setDutyCycleCommand(TEST_FORWARD_DUTY_CYCLE),
            flywheel,
            FLYWHEEL_SETTLE_SECONDS,
            FLYWHEEL_SAMPLE_SECONDS,
            List.of(
                metric(
                    VELOCITY_MOTOR_0_RPM,
                    RPM_UNIT,
                    Aggregation.MEAN,
                    () -> flywheel.getVelocityRpm(0)),
                metric(
                    VELOCITY_MOTOR_1_RPM,
                    RPM_UNIT,
                    Aggregation.MEAN,
                    () -> flywheel.getVelocityRpm(1)),
                metric(
                    STATOR_CURRENT_MOTOR_0_AMPS,
                    AMPS_UNIT,
                    Aggregation.MAX,
                    () -> flywheel.getStatorCurrentAmps(0)),
                metric(
                    STATOR_CURRENT_MOTOR_1_AMPS,
                    AMPS_UNIT,
                    Aggregation.MAX,
                    () -> flywheel.getStatorCurrentAmps(1))),
            () -> flywheel.isConnected(0) && flywheel.isConnected(1),
            flywheel.hasHardware()),
        step(
            "FlywheelSpindown",
            () -> flywheel.setDutyCycleCommand(TEST_STOP_DUTY_CYCLE),
            flywheel,
            FLYWHEEL_SPINDOWN_SETTLE_SECONDS,
            FLYWHEEL_SPINDOWN_SAMPLE_SECONDS,
            List.of(
                metric(
                    VELOCITY_MOTOR_0_RPM,
                    RPM_UNIT,
                    Aggregation.FINAL,
                    () -> flywheel.getVelocityRpm(0)),
                metric(
                    VELOCITY_MOTOR_1_RPM,
                    RPM_UNIT,
                    Aggregation.FINAL,
                    () -> flywheel.getVelocityRpm(1))),
            () -> flywheel.isConnected(0) && flywheel.isConnected(1),
            flywheel.hasHardware()),
        step(
            "FlywheelKickerForward",
            () -> flywheelKicker.setDutyCycleCommand(TEST_FORWARD_DUTY_CYCLE),
            flywheelKicker,
            KICKER_SETTLE_SECONDS,
            KICKER_SAMPLE_SECONDS,
            singleMotorMetrics(
                flywheelKicker::getVelocityRpm, flywheelKicker::getStatorCurrentAmps),
            connectivityUnavailable,
            flywheelKicker.hasHardware()),
        step(
            "FlywheelKickerReverse",
            () -> flywheelKicker.setDutyCycleCommand(TEST_REVERSE_DUTY_CYCLE),
            flywheelKicker,
            KICKER_SETTLE_SECONDS,
            KICKER_SAMPLE_SECONDS,
            singleMotorMetrics(
                flywheelKicker::getVelocityRpm, flywheelKicker::getStatorCurrentAmps),
            connectivityUnavailable,
            flywheelKicker.hasHardware()),
        step(
            "HopperRollerForward",
            () -> hopperRoller.setDutyCycleCommand(TEST_FORWARD_DUTY_CYCLE),
            hopperRoller,
            HOPPER_ROLLER_SETTLE_SECONDS,
            HOPPER_ROLLER_SAMPLE_SECONDS,
            singleMotorMetrics(hopperRoller::getVelocityRpm, hopperRoller::getStatorCurrentAmps),
            connectivityUnavailable,
            hopperRoller.hasHardware()),
        step(
            "HopperRollerReverse",
            () -> hopperRoller.setDutyCycleCommand(TEST_REVERSE_DUTY_CYCLE),
            hopperRoller,
            HOPPER_ROLLER_SETTLE_SECONDS,
            HOPPER_ROLLER_SAMPLE_SECONDS,
            singleMotorMetrics(hopperRoller::getVelocityRpm, hopperRoller::getStatorCurrentAmps),
            connectivityUnavailable,
            hopperRoller.hasHardware()),
        step(
            "HopperSensor",
            () -> null,
            null,
            SENSOR_SETTLE_SECONDS,
            SENSOR_SAMPLE_SECONDS,
            List.of(
                metric(
                    DISTANCE_METERS,
                    METERS_UNIT,
                    Aggregation.FINAL,
                    hopperSensor::getDistanceMeters)),
            hopperSensor::isConnected,
            hopperSensor.hasHardware()));
  }

  private static List<MetricCheck> intakeRollerMetrics(IntakeRoller intakeRoller) {
    return List.of(
        metric(
            VELOCITY_MOTOR_0_RPM, RPM_UNIT, Aggregation.MEAN, () -> intakeRoller.getVelocityRpm(0)),
        metric(
            VELOCITY_MOTOR_1_RPM, RPM_UNIT, Aggregation.MEAN, () -> intakeRoller.getVelocityRpm(1)),
        metric(
            STATOR_CURRENT_MOTOR_0_AMPS,
            AMPS_UNIT,
            Aggregation.MEAN,
            () -> intakeRoller.getStatorCurrentAmps(0)),
        metric(
            STATOR_CURRENT_MOTOR_1_AMPS,
            AMPS_UNIT,
            Aggregation.MEAN,
            () -> intakeRoller.getStatorCurrentAmps(1)));
  }

  private static List<MetricCheck> singleMotorMetrics(
      DoubleSupplier velocityRpm, DoubleSupplier statorCurrentAmps) {
    return List.of(
        metric(VELOCITY_RPM, RPM_UNIT, Aggregation.MEAN, velocityRpm),
        metric(STATOR_CURRENT_AMPS, AMPS_UNIT, Aggregation.MEAN, statorCurrentAmps));
  }

  private static MetricCheck metric(
      String name, String unit, Aggregation aggregation, DoubleSupplier measurement) {
    return new MetricCheck(name, unit, aggregation, measurement);
  }

  /**
   * Builds one step.
   *
   * @param subsystem subsystem the actuation drives, or {@code null} when the step does not actuate
   *     hardware (the step's requirement is carried by the whole check command)
   */
  private static SystemCheckStep step(
      String name,
      Supplier<Command> actuation,
      Subsystem subsystem,
      double settleSeconds,
      double sampleSeconds,
      List<MetricCheck> metrics,
      BooleanSupplier connected,
      boolean hardwarePresent) {
    return new SystemCheckStep(
        name,
        actuation,
        settleSeconds,
        sampleSeconds,
        metrics,
        connected,
        hardwarePresent,
        subsystem);
  }
}
