// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Intake.IntakePivot;

public class IntakePivotIONoop implements IntakePivotIO {
  public void setZero() {}

  public void setPosition(double position) {}

  public void setPositionSmooth(double position) {}

  public void setPositionAggressive(double position) {}

  public void setDutyCycle(double value) {}

  public void enableBrakeMode() {}

  public void disableBrakeMode() {}

  @Override
  public boolean isNoop() {
    return true;
  }

  @Override
  public void updateInputs(IntakePivotIOInputs inputs) {
    inputs.connected = true;
  }
}
