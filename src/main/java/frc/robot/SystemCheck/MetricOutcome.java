// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/**
 * Result of evaluating one metric against its baseline.
 *
 * @param metricName metric name
 * @param unit unit of the measurement
 * @param aggregation aggregation used to produce the measured value
 * @param measuredValue aggregated measured value
 * @param expectedMin lower baseline bound (NaN when no baseline exists)
 * @param expectedMax upper baseline bound (NaN when no baseline exists)
 * @param result evaluation result
 * @param reason human-readable reason for non-pass results
 */
public record MetricOutcome(
    String metricName,
    String unit,
    Aggregation aggregation,
    double measuredValue,
    double expectedMin,
    double expectedMax,
    SystemCheckResult result,
    String reason) {

  /**
   * Evaluates a measured value against an optional baseline.
   *
   * <p>Non-finite measurements are {@code ERROR} regardless of baseline availability; finite values
   * with a missing baseline are {@code SKIPPED}; finite values outside the inclusive baseline band
   * are {@code FAIL}.
   *
   * @param check the metric definition
   * @param measuredValue aggregated measured value
   * @param baseline generated baseline, or {@code null} if none exists for this robot/step/metric
   * @return outcome
   */
  public static MetricOutcome evaluate(
      MetricCheck check, double measuredValue, MetricBaseline baseline) {
    if (!Double.isFinite(measuredValue)) {
      return new MetricOutcome(
          check.name(),
          check.unit(),
          check.aggregation(),
          measuredValue,
          baseline == null ? Double.NaN : baseline.min(),
          baseline == null ? Double.NaN : baseline.max(),
          SystemCheckResult.ERROR,
          "InvalidMeasurement");
    }
    if (baseline == null) {
      return new MetricOutcome(
          check.name(),
          check.unit(),
          check.aggregation(),
          measuredValue,
          Double.NaN,
          Double.NaN,
          SystemCheckResult.SKIPPED,
          "NoBaseline");
    }
    if (!baseline.contains(measuredValue)) {
      return new MetricOutcome(
          check.name(),
          check.unit(),
          check.aggregation(),
          measuredValue,
          baseline.min(),
          baseline.max(),
          SystemCheckResult.FAIL,
          String.format(
              "%.2f %s not in [%.2f, %.2f] %s",
              measuredValue, check.unit(), baseline.min(), baseline.max(), check.unit()));
    }
    return new MetricOutcome(
        check.name(),
        check.unit(),
        check.aggregation(),
        measuredValue,
        baseline.min(),
        baseline.max(),
        SystemCheckResult.PASS,
        "");
  }
}
