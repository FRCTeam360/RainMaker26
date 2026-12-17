// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/** Operating mode of a system check run. */
public enum SystemCheckMode {
  /**
   * Runs the same actuation profile as a check but performs no pass/fail evaluation. Measured
   * values are logged and used by {@code scripts/build_system_check_baselines.py} to generate
   * baselines from known-good logs.
   */
  CAPTURE,
  /** Runs the actuation profile, compares measurements against generated baselines, and alerts. */
  CHECK
}
