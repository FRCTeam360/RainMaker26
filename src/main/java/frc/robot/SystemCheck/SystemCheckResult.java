// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

import java.util.List;

/** Result of a metric, step, or whole system check run. */
public enum SystemCheckResult {
  PASS,
  FAIL,
  SKIPPED,
  ERROR;

  /**
   * Combines metric outcomes into a single step result.
   *
   * <p>Precedence: {@code ERROR} > {@code FAIL} > {@code SKIPPED} > {@code PASS}. An empty outcome
   * list is {@code SKIPPED}.
   *
   * @param outcomes metric outcomes for the step
   * @return combined result
   */
  public static SystemCheckResult combineMetrics(List<MetricOutcome> outcomes) {
    if (outcomes.isEmpty()) {
      return SKIPPED;
    }
    boolean anyError = false;
    boolean anyFail = false;
    boolean anyPass = false;
    boolean anySkip = false;
    for (MetricOutcome outcome : outcomes) {
      switch (outcome.result()) {
        case ERROR -> anyError = true;
        case FAIL -> anyFail = true;
        case PASS -> anyPass = true;
        case SKIPPED -> anySkip = true;
      }
    }
    return combineFlags(anyError, anyFail, anySkip, anyPass);
  }

  /**
   * Combines step results into an overall run result.
   *
   * @param results step results
   * @return combined result
   */
  public static SystemCheckResult combineSteps(List<SystemCheckResult> results) {
    if (results.isEmpty()) {
      return SKIPPED;
    }
    boolean anyError = false;
    boolean anyFail = false;
    boolean anyPass = false;
    boolean anySkip = false;
    for (SystemCheckResult result : results) {
      switch (result) {
        case ERROR -> anyError = true;
        case FAIL -> anyFail = true;
        case PASS -> anyPass = true;
        case SKIPPED -> anySkip = true;
      }
    }
    return combineFlags(anyError, anyFail, anySkip, anyPass);
  }

  private static SystemCheckResult combineFlags(
      boolean anyError, boolean anyFail, boolean anySkip, boolean anyPass) {
    if (anyError) {
      return ERROR;
    }
    if (anyFail) {
      return FAIL;
    }
    if (anySkip) {
      return SKIPPED;
    }
    if (anyPass) {
      return PASS;
    }
    return SKIPPED;
  }
}
