package frc.robot.subsystems.Indexer;

public class IndexerIONoop implements IndexerIO {
  public void setDutyCycle(double dutyCycle) {}

  public void setVelocity(double velocity) {}

  @Override
  public boolean isNoop() {
    return true;
  }
}
