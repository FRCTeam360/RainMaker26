// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Shooter.Hood;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.ControlState;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Hood extends SubsystemBase {
  // Constants
  private static final double TOLERANCE = 1.0;
  private static final double HOOD_UP_THRESHOLD = 2.0; // degrees - threshold for "hood is up"
  private static final double SOFT_LIMIT_PROXIMITY_DEGREES = 5.0;
  private static final double FORWARD_SOFT_LIMIT_DEGREES = 42.0;
  private static final double REVERSE_SOFT_LIMIT_DEGREES = 0.0;

  // IO fields
  private final HoodIO io;
  private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

  // Alert
  private final Alert hoodUpAlert = new Alert("Hood is UP", AlertType.kWarning);

  // Other fields
  private DoubleSupplier hoodAngleSupplier = () -> 0.0;
  private BooleanSupplier shouldDuck = () -> false;

  private final Alert motorDisconnected = new Alert("Hood motor disconnected!", AlertType.kError);

  // Enums
  public enum HoodWantedStates {
    IDLE,
    AIMING,
    DUCKED
  }

  public enum HoodInternalStates {
    OFF,
    MOVING,
    AT_SETPOINT,
    ZEROING
  }

  // State variables
  private HoodWantedStates wantedState = HoodWantedStates.IDLE;
  private HoodInternalStates currentState = HoodInternalStates.OFF;
  private HoodInternalStates previousState = HoodInternalStates.OFF;
  private ControlState controlState = ControlState.SUPERSTRUCTURE;

  // Constructor

  /** Creates a new Hood. */
  public Hood(HoodIO io) {
    this.io = io;
  }

  // State machine methods

  public HoodInternalStates getState() {
    return currentState;
  }

  public void setWantedState(HoodWantedStates state) {
    wantedState = state;
  }

  public void setControlState(ControlState controlState) {
    this.controlState = controlState;
  }

  /**
   * Sets the supplier for the hood angle from the shot calculator.
   *
   * @param hoodAngleSupplier a DoubleSupplier providing the desired hood angle
   */
  public void setHoodAngleSupplier(DoubleSupplier hoodAngleSupplier) {
    this.hoodAngleSupplier = hoodAngleSupplier;
  }

  /**
   * Sets the supplier that determines whether the hood should duck to zero in PASSIVE_PREP state.
   *
   * @param shouldDuck a BooleanSupplier returning true when the hood should retract to zero
   */
  public void setShouldDuckSupplier(BooleanSupplier shouldDuck) {
    this.shouldDuck = shouldDuck;
  }

  private void updateState() {
    previousState = currentState;

    switch (wantedState) {
      case AIMING:
        holdShootingPosition();
        break;
      case DUCKED:
        // TODO: keep as is until we are confident with our localization to not default to ducking
        // when in PASSIVE_PREP mode. We currently call this for logging purposes to validate the
        // logic works
        var unused = shouldDuck.getAsBoolean(); // called for logging side-effects only
        currentState = HoodInternalStates.ZEROING;
        break;
      case IDLE:
      default:
        currentState = HoodInternalStates.OFF;
        break;
    }
  }

  private boolean isNearSoftLimit(double targetDegrees) {
    return targetDegrees <= REVERSE_SOFT_LIMIT_DEGREES + SOFT_LIMIT_PROXIMITY_DEGREES
        || targetDegrees >= FORWARD_SOFT_LIMIT_DEGREES - SOFT_LIMIT_PROXIMITY_DEGREES;
  }

  private void applyState() {
    switch (currentState) {
      case MOVING:
      case AT_SETPOINT:
        double target = hoodAngleSupplier.getAsDouble();
        if (isNearSoftLimit(target)) {
          setPositionSmooth(target);
        } else {
          setPositionAggressive(target);
        }
        break;
      case ZEROING:
        moveHoodToZero();
        break;
      case OFF:
      default:
        setDutyCycle(0.0);
        break;
    }
  }

  // Subsystem state helpers
  private void moveHoodToZero() {
    setPositionSmooth(0.0);
  }

  private void holdShootingPosition() {
    if (atSetpoint(hoodAngleSupplier)) {
      currentState = HoodInternalStates.AT_SETPOINT;
    } else {
      currentState = HoodInternalStates.MOVING;
    }
  }

  public boolean atSetpoint(double setpoint) {
    return Math.abs(getPosition() - setpoint) < TOLERANCE;
  }

  public boolean atSetpoint(DoubleSupplier setpoint) {
    return atSetpoint(setpoint.getAsDouble());
  }

  // IO delegation methods

  public void setDutyCycle(double dutyCycle) {
    io.setDutyCycle(dutyCycle);
  }

  public void setPositionSmooth(double position) {
    io.setPositionSmooth(position);
  }

  public void setPositionAggressive(double position) {
    io.setPositionAggressive(position);
  }

  public double getPosition() {
    return inputs.position;
  }

  public void setZero() {
    io.setZero();
  }

  public void stop() {
    io.setDutyCycle(0);
  }

  /** Returns true when this subsystem is backed by physical hardware (not a Noop IO). */
  public boolean hasHardware() {
    return !io.isNoop();
  }

  /** Returns the hood motor stator current in amps. */
  public double getStatorCurrentAmps() {
    return inputs.statorCurrent;
  }

  /** Returns true when the hood motor is connected. */
  public boolean isConnected() {
    return inputs.connected;
  }

  // Command factory methods

  public Command setDutyCycleCommand(double value) {
    return this.setDutyCycleCommand(() -> value);
  }

  public Command setDutyCycleCommand(DoubleSupplier valueSup) {
    return this.runEnd(() -> io.setDutyCycle(valueSup.getAsDouble()), () -> io.setDutyCycle(0.0));
  }

  public Command setPositionCommand(DoubleSupplier position) {
    return this.run(() -> io.setPositionSmooth(position.getAsDouble()));
  }

  public Command setPositionCommand(double position) {
    return this.setPositionCommand(() -> position);
  }

  public Command zero() {
    return this.runOnce(() -> setZero());
  }

  public Command moveToZeroAndZero() {
    final double ZERO_DUTY_CYCLE = -0.05;
    final double ZERO_TIMEOUT_SECONDS = 3.0;
    final double ZERO_SETTLE_SECONDS = 2.0;
    return runOnce(() -> this.controlState = ControlState.INDEPENDENT)
        .andThen(
            Commands.runEnd(() -> io.setDutyCycle(ZERO_DUTY_CYCLE), () -> io.setDutyCycle(0.0))
                .withTimeout(ZERO_TIMEOUT_SECONDS))
        .andThen(Commands.waitSeconds(ZERO_SETTLE_SECONDS))
        .andThen(zero())
        .andThen(runOnce(() -> this.controlState = ControlState.SUPERSTRUCTURE));
  }

  // periodic

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Subsystems/Hood", inputs);

    if (controlState == ControlState.SUPERSTRUCTURE) {
      updateState();
      applyState();
    }

    // Update hood up alert - triggers when hood is not ducked and position is above threshold
    boolean isHoodUp =
        (wantedState != HoodWantedStates.DUCKED
            && currentState != HoodInternalStates.ZEROING
            && getPosition() > HOOD_UP_THRESHOLD);
    hoodUpAlert.set(isHoodUp);

    Logger.recordOutput("Superstructure/Subsystems/Hood/WantedState", wantedState);
    Logger.recordOutput("Superstructure/Subsystems/Hood/CurrentState", currentState);
    Logger.recordOutput("Superstructure/Subsystems/Hood/PreviousState", previousState);
    Logger.recordOutput("Superstructure/Subsystems/Hood/ControlState", controlState);
    Logger.recordOutput("Superstructure/Subsystems/Hood/IsHoodUp", isHoodUp);
    SmartDashboard.putString(
        "Superstructure/Subsystems/Hood/CurrentHoodState", currentState.toString());
    motorDisconnected.set(!inputs.connected);
  }
}
