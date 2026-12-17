// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/**
 * Preallocated sample accumulator for all metrics of one step. Avoids per-cycle allocation during
 * sampling.
 */
final class StepAccumulator {
  private final int metricCount;
  private final double[] sums;
  private final double[] maxes;
  private final double[] mins;
  private final double[] lasts;
  private final int[] counts;
  private final boolean[] invalid;

  StepAccumulator(int metricCount) {
    this.metricCount = metricCount;
    sums = new double[metricCount];
    maxes = new double[metricCount];
    mins = new double[metricCount];
    lasts = new double[metricCount];
    counts = new int[metricCount];
    invalid = new boolean[metricCount];
    reset();
  }

  /** Clears all accumulated samples. */
  void reset() {
    for (int i = 0; i < metricCount; i++) {
      sums[i] = 0.0;
      maxes[i] = Double.NEGATIVE_INFINITY;
      mins[i] = Double.POSITIVE_INFINITY;
      lasts[i] = 0.0;
      counts[i] = 0;
      invalid[i] = false;
    }
  }

  /**
   * Adds a sample for one metric.
   *
   * @param index metric index
   * @param value sample value
   */
  void add(int index, double value) {
    if (index < 0 || index >= metricCount) {
      return;
    }
    if (Double.isNaN(value)) {
      invalid[index] = true;
    }
    sums[index] += value;
    if (value > maxes[index]) {
      maxes[index] = value;
    }
    if (value < mins[index]) {
      mins[index] = value;
    }
    lasts[index] = value;
    counts[index]++;
  }

  /**
   * Returns the aggregated value for one metric.
   *
   * @param index metric index
   * @param aggregation aggregation to apply
   * @return aggregated value, or {@code NaN} if no samples were collected or any sample was NaN
   */
  double value(int index, Aggregation aggregation) {
    if (index < 0 || index >= metricCount || invalid[index]) {
      return Double.NaN;
    }
    return aggregation.aggregate(
        sums[index], maxes[index], mins[index], lasts[index], counts[index]);
  }
}
