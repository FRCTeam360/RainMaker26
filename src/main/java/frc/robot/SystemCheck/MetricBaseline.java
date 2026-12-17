// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/**
 * Inclusive baseline operating band for a single metric.
 *
 * @param min lower bound (in the metric's units)
 * @param max upper bound (in the metric's units)
 */
public record MetricBaseline(double min, double max) {
  public MetricBaseline {
    if (Double.isNaN(min) || Double.isNaN(max) || min > max) {
      throw new IllegalArgumentException("Invalid baseline bounds: min=" + min + ", max=" + max);
    }
  }

  /**
   * Returns whether the value falls within the inclusive band. NaN values always return false.
   *
   * @param value measured value
   * @return true if {@code min <= value <= max}
   */
  public boolean contains(double value) {
    return !Double.isNaN(value) && value >= min && value <= max;
  }
}
