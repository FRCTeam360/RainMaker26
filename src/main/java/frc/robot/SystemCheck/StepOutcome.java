// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import java.util.List;

/**
 * Result of one system check step.
 *
 * @param stepName step name
 * @param result combined step result
 * @param reason step-level failure/skip reason (empty when passing)
 * @param metrics per-metric outcomes
 */
public record StepOutcome(
    String stepName, SystemCheckResult result, String reason, List<MetricOutcome> metrics) {
  public StepOutcome {
    metrics = List.copyOf(metrics);
  }
}
