// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * One measured metric within a system check step.
 *
 * @param name metric name (also the baseline key within the step)
 * @param unit unit of the measurement, used in logs and alert text
 * @param aggregation aggregation applied to samples in the sample window
 * @param measurement supplier for the live measurement
 */
public record MetricCheck(
    String name, String unit, Aggregation aggregation, DoubleSupplier measurement) {
  public MetricCheck {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(unit, "unit");
    Objects.requireNonNull(aggregation, "aggregation");
    Objects.requireNonNull(measurement, "measurement");
    if (name.isBlank()) {
      throw new IllegalArgumentException("Metric name must not be blank");
    }
  }
}
