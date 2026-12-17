package frc.robot.subsystems.Intake.IntakeRoller;

public class IntakeRollerIONoop implements IntakeRollerIO {
  public void setDutyCycle(double value) {}

  public void setVelocity(double velocity) {}

  public void stop() {}

  @Override
  public boolean isNoop() {
    return true;
  }
}
