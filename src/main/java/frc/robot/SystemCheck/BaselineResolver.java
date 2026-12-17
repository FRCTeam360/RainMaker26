// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/** Resolves the baseline for a step/metric pair, or {@code null} if none is available. */
@FunctionalInterface
public interface BaselineResolver {
  /**
   * Looks up a baseline.
   *
   * @param stepName step name
   * @param metricName metric name
   * @return baseline, or {@code null} when no baseline exists for the current robot configuration
   */
  MetricBaseline resolve(String stepName, String metricName);
}
