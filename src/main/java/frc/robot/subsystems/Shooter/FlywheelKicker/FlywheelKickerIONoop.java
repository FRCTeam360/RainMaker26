package frc.robot.subsystems.Shooter.FlywheelKicker;

public class FlywheelKickerIONoop implements FlywheelKickerIO {
  public void setDutyCycle(double dutyCycle) {}

  public void setVelocity(double rpm) {}

  public void setSpinupVelocityControl(double rpm) {}

  public void setHoldVelocityControl(double rpm) {}

  @Override
  public boolean isNoop() {
    return true;
  }
}
