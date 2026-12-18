// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * One step of a system check: a finite actuation profile followed by a measurement window.
 *
 * @param name step name (also the baseline lookup key)
 * @param actuation supplier for the actuation command (fresh command per run); may return {@code
 *     null} for steps that do not actuate hardware
 * @param settleSeconds time to wait after starting actuation before sampling begins
 * @param sampleSeconds duration of the sampling window
 * @param metrics metrics measured during the sampling window
 * @param connected connectivity check gating actuation; fails the step before actuation if false
 * @param hardwarePresent true when the subsystem has physical hardware (false for Noop IOs)
 * @param subsystem subsystem this step's actuation drives, or {@code null} for steps that do not
 *     actuate hardware (the step's requirement is declared on the whole check command so the
 *     scheduler serializes it against every other command using that subsystem)
 */
public record SystemCheckStep(
    String name,
    Supplier<Command> actuation,
    double settleSeconds,
    double sampleSeconds,
    List<MetricCheck> metrics,
    BooleanSupplier connected,
    boolean hardwarePresent,
    Subsystem subsystem) {
  public SystemCheckStep {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(actuation, "actuation");
    Objects.requireNonNull(metrics, "metrics");
    Objects.requireNonNull(connected, "connected");
    if (name.isBlank()) {
      throw new IllegalArgumentException("Step name must not be blank");
    }
    if (!Double.isFinite(settleSeconds) || settleSeconds < 0.0) {
      throw new IllegalArgumentException("settleSeconds must be non-negative and finite");
    }
    if (!Double.isFinite(sampleSeconds) || sampleSeconds <= 0.0) {
      throw new IllegalArgumentException("sampleSeconds must be positive and finite");
    }
    metrics = List.copyOf(metrics);
  }

  /**
   * Returns the total time this step needs from actuation start to end of sampling, in seconds.
   *
   * @return settle + sample duration
   */
  public double totalSeconds() {
    return settleSeconds + sampleSeconds;
  }
}
