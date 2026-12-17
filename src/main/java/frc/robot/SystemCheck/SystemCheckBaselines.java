// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

// GENERATED FILE - DO NOT EDIT BY HAND.
// Produced by scripts/build_system_check_baselines.py from logs of known-good runs.
// Generated: 2026-12-17 02:45 UTC

package frc.robot.SystemCheck;

import frc.robot.Constants.RobotType;
import java.util.Map;

/** Baseline operating bands generated from nominal system check capture logs. */
public final class SystemCheckBaselines {
  private SystemCheckBaselines() {}

  private static final Map<String, Map<String, MetricBaseline>> COMPBOT = Map.of();

  private static final Map<String, Map<String, MetricBaseline>> PRACTICEBOT = Map.of();

  private static final Map<String, Map<String, MetricBaseline>> WOODBOT = Map.of();

  /**
   * Returns the generated baseline for a step metric on a robot type.
   *
   * @param robotType robot configuration
   * @param stepName system check step name
   * @param metricName metric name within the step
   * @return baseline bounds, or {@code null} if none was generated
   */
  public static MetricBaseline get(RobotType robotType, String stepName, String metricName) {
    Map<String, Map<String, MetricBaseline>> robotTable =
        switch (robotType) {
          case COMPBOT -> COMPBOT;
          case PRACTICEBOT -> PRACTICEBOT;
          case WOODBOT -> WOODBOT;
          default -> Map.of();
        };
    Map<String, MetricBaseline> stepTable = robotTable.get(stepName);
    if (stepTable == null) {
      return null;
    }
    return stepTable.get(metricName);
  }
}
