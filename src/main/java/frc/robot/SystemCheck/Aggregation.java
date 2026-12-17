// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.SystemCheck;

/**
 * Aggregation applied to samples collected during a step's sample window.
 *
 * <p>The same aggregation is used at runtime and by the offline baseline builder (which reads the
 * already-aggregated value logged per capture run), so baseline bounds and check measurements are
 * always directly comparable.
 */
public enum Aggregation {
  /** Arithmetic mean of all samples in the window. */
  MEAN {
    @Override
    public double aggregate(double sum, double max, double min, double last, int count) {
      return count > 0 ? sum / count : Double.NaN;
    }
  },
  /** Maximum sample in the window. */
  MAX {
    @Override
    public double aggregate(double sum, double max, double min, double last, int count) {
      return count > 0 ? max : Double.NaN;
    }
  },
  /** Minimum sample in the window. */
  MIN {
    @Override
    public double aggregate(double sum, double max, double min, double last, int count) {
      return count > 0 ? min : Double.NaN;
    }
  },
  /** Last sample in the window. */
  FINAL {
    @Override
    public double aggregate(double sum, double max, double min, double last, int count) {
      return count > 0 ? last : Double.NaN;
    }
  };

  /**
   * Computes the aggregated value from accumulated samples.
   *
   * @param sum sum of all samples
   * @param max maximum sample (or {@code -Infinity} when no samples were collected)
   * @param min minimum sample (or {@code +Infinity} when no samples were collected)
   * @param last most recent sample
   * @param count number of samples collected
   * @return aggregated value, or {@code NaN} if no samples were collected
   */
  public abstract double aggregate(double sum, double max, double min, double last, int count);
}
