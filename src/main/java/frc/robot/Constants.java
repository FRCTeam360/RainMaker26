// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.hal.HALUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  // This is to load the apriltag field layout on robot initialization.
  // It prevents our robot code from having a 5 second initial lag on enablement
  // after new code is
  // deployed.
  // This is load bearing code like that coconut jpg that keeps TF2 running -_-
  public static final AprilTagFieldLayout FIELD_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

  public static Alliance AUTO_WINNER;

  // TODO: Measure the Quest headset mount on the robot.
  // Robot center to Quest headset: X forward, Y left, Z up (meters and radians).
  public static final Transform3d ROBOT_TO_QUEST =
      new Transform3d(new Translation3d(0.0, 0.0, 0.0), new Rotation3d(0.0, 0.0, 0.0));

  public static enum RobotType {
    SIM,
    WOODBOT,
    COMPBOT,
    PRACTICEBOT,
    REPLAY,
    DRIVEBASE_2025,
    DRIVEBASE_2024
  }

  /** Frames to skip between processed frames while disabled. Only affects Limelight 4. */
  public static final int DISABLED_THROTTLE_SKIP_FRAMES = 200;

  /** Frames to skip between processed frames while enabled. Only affects Limelight 4. */
  public static final int ENABLED_THROTTLE_SKIP_FRAMES = 0;

  static RobotType robotType;

  public static LinearVelocity getMaxSpeed() {
    switch (getRobotType()) {
      case WOODBOT:
        return WoodBotConstants.maxSpeed;
      case COMPBOT:
        return CompBotConstants.maxSpeed;
      case PRACTICEBOT:
        return PracticeBotConstants.maxSpeed;
      case SIM:
        return SimulationConstants.maxSpeed;
      case DRIVEBASE_2025:
        return Drivebase2025Constants.maxSpeed;
      case DRIVEBASE_2024:
        return Drivebase2024Constants.maxSpeed;
      default:
        return PracticeBotConstants.maxSpeed;
    }
  }

  public static AngularVelocity getMaxAngularVelocity() {
    switch (getRobotType()) {
      case WOODBOT:
        return WoodBotConstants.maxAngularVelocity;
      case COMPBOT:
        return CompBotConstants.maxAngularVelocity;
      case PRACTICEBOT:
        return PracticeBotConstants.maxAngularVelocity;
      case SIM:
        return SimulationConstants.maxAngularVelocity;
      case DRIVEBASE_2025:
        return Drivebase2025Constants.maxAngularVelocity;
      case DRIVEBASE_2024:
        return Drivebase2024Constants.maxAngularVelocity;
      default:
        return PracticeBotConstants.maxAngularVelocity;
    }
  }

  public static RobotType getRobotType() {
    if (robotType != null) {
      return robotType;
    }
    return initRobotType();
  }

  private static RobotType initRobotType() {
    if (!Robot.isReal()) { // Check sim first to avoid empty serial address matching COMP
      robotType = Constants.RobotType.SIM;
      return robotType;
    }

    String serialAddress = HALUtil.getSerialNumber();

    if (serialAddress.equals(SerialAddressConstants.WOOD_SERIAL_ADDRESS)) {
      robotType = Constants.RobotType.WOODBOT;
    } else if (!SerialAddressConstants.COMP_SERIAL_ADDRESS.isEmpty()
        && serialAddress.equals(SerialAddressConstants.COMP_SERIAL_ADDRESS)) {
      robotType = Constants.RobotType.COMPBOT;
    } else if (serialAddress.equals(SerialAddressConstants.PRACTICE_SERIAL_ADDRESS)) {
      robotType = Constants.RobotType.PRACTICEBOT;
    } else if (serialAddress.equals(SerialAddressConstants.DRIVEBASE_2025_SERIAL_ADDRESS)) {
      robotType = Constants.RobotType.DRIVEBASE_2025;
    } else if (serialAddress.equals(SerialAddressConstants.DRIVEBASE_2024_SERIAL_ADDRESS)) {
      robotType = Constants.RobotType.DRIVEBASE_2024;
    } else {
      robotType = Constants.RobotType.COMPBOT;
    }
    return robotType;
  }

  public static final class IOConstants {

    // === LOGGING PATHS ===
    public static final String DEFAULT_LOG_DIRECTORY = "/home/lvuser/logs";

    // === USB PATHS ===
    public static final String USB_ROOT_DIRECTORY = "/U";

    // === POWER DISTRIBUTION ===
    public static final int PDH_CAN_ID = 1; // REV PDH default CAN ID
  }

  public static final CANBus RIO_CANBUS = new CANBus("rio");

  public static class WoodBotConstants {
    // === INTAKE ===
    public static final int INTAKE_ROLLER_SENSOR_PORT = 0;
    public static final int INTAKE_ROLLER_ID = 15;
    public static final int INTAKE_PIVOT_ID = 0;

    // === HOPPER ===
    public static final int INDEXER_SENSOR_PORT = 1;
    public static final int INDEXER_ID = 16;

    // === FLYWHEEL ===
    public static final int FLYWHEEL_KICKER_ID = 17;
    public static final int FLYWHEEL_KICKER_SENSOR_ID = 2;
    public static final int FLYWHEEL_RIGHT_ID = 18;
    public static final int FLYWHEEL_LEFT_ID = 19;

    // === HOOD ===
    public static final int HOOD_ID = 20;

    // === LIMELIGHT ===
    public static final String LIMELIGHT_3 = "limelight";
    public static final String LIMELIGHT_4 = "limelight-two";

    // === MAXIMUMS ===
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(4.85);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(4.0);

    // === CANBUS ===
    public static final CANBus CANBUS = new CANBus("Default Name");

    // === PATHPLANNER CONFIG (as of Feb 20th tuning) ===
    public static final double MASS_KG = 60.0;
    public static final double MOI = 4.5;
    public static final double WHEEL_RADIUS_METERS = 0.048;
    public static final double MAX_DRIVE_SPEED_MPS = 4.69;
    public static final double WHEEL_COF = 1.3;
    public static final double DRIVE_GEARING = 6.03;
    public static final double DRIVE_CURRENT_LIMIT_AMPS = 80.0;
    public static final double MODULE_OFFSET_METERS = 0.301;

    /**
     * Creates a hardcoded RobotConfig for the WoodBot using known tuned constants.
     *
     * @return RobotConfig for the WoodBot
     */
    public static RobotConfig createPathPlannerConfig() {
      ModuleConfig moduleConfig =
          new ModuleConfig(
              WHEEL_RADIUS_METERS,
              MAX_DRIVE_SPEED_MPS,
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1),
              DRIVE_GEARING,
              DRIVE_CURRENT_LIMIT_AMPS,
              1);

      return new RobotConfig(
          MASS_KG,
          MOI,
          moduleConfig,
          new Translation2d(MODULE_OFFSET_METERS, MODULE_OFFSET_METERS),
          new Translation2d(MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS),
          new Translation2d(-MODULE_OFFSET_METERS, MODULE_OFFSET_METERS),
          new Translation2d(-MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS));
    }

    // === SHOT CALCULATOR ===
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    public static final double INDEXER_TO_FLYWHEEL_SECONDS = 0.4;

    public static final double MIN_SHOT_DISTANCE_METERS = 1.0;
    public static final double MAX_SHOT_DISTANCE_METERS = 5.0;

    static {
      // === SHOOTING VALUES ===
      shotHoodAngleMap.put(5.0, 20.0);
      shotHoodAngleMap.put(4.0, 18.0);
      shotHoodAngleMap.put(3.0, 16.0);
      shotHoodAngleMap.put(2.0, 11.0); // THIS IS GOOD
      shotHoodAngleMap.put(1.0, 8.0); // THIS IS GOOD
      shotHoodAngleMap.put(0.0, 6.0);

      // === SHOOTING VALUES ===
      shotFlywheelSpeedMap.put(5.0, 3250.0);
      shotFlywheelSpeedMap.put(4.0, 3250.0);
      shotFlywheelSpeedMap.put(3.0, 3000.0);
      shotFlywheelSpeedMap.put(2.0, 2500.0); // THIS IS GOOD
      shotFlywheelSpeedMap.put(0.0, 2250.0);

      timeOfFlightMap.put(1.939, 0.82);
      timeOfFlightMap.put(3.011, 1.26);
      timeOfFlightMap.put(4.704, 1.37);

      // === PASSING VALUES === (TODO: change placeholder values)
      passFlywheelSpeedMap.put(6.0, 4000.0);

      // === PASSING VALUES === (TODO: change placeholder values)
      passHoodAngleMap.put(6.0, 22.0);
    }
  }

  public static class PracticeBotConstants {
    // === SHOT CALCULATOR ===
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    public static final double HOOD_OFFSET = 2.0;

    public static final double INDEXER_TO_FLYWHEEL_SECONDS = 0.4;

    public static final double MIN_SHOT_DISTANCE_METERS = 1.25;
    public static final double MAX_SHOT_DISTANCE_METERS = 6.0;

    public static final double MIN_PASS_DISTANCE_METERS = 1.0;
    public static final double MAX_PASS_DISTANCE_METERS = 12.0;

    // === INTAKE ===
    public static final int INTAKE_PIVOT_ID = 14;
    public static final int LEFT_INTAKE_ROLLER_ID = 15;
    public static final int RIGHT_INTAKE_ROLLER_ID = 25;

    // === FLYWHEEL ===
    public static final int FLYWHEEL_RIGHT_ID = 18;
    public static final int FLYWHEEL_LEFT_ID = 19;

    // === FLYWHEEL KICKER ===
    public static final int FLYWHEEL_KICKER_ID = 20;

    // === HOPPER SENSOR ===
    public static final int HOPPER_SENSOR_ID = 21;

    // === HOPPER ===
    public static final int HOPPER_ROLLER_ID = 22;
    public static final int TWINDEXER_ID = 23;
    // public static final int HOPPER_SENSOR_ID = 25;

    // === HOOD ===
    public static final int HOOD_ID = 24;

    // === LIMELIGHT ===
    public static final String LIMELIGHT_RIGHT = "limelight-right";
    public static final String LIMELIGHT_LEFT = "limelight-left";

    // === CANBUS ===
    public static final CANBus CANBUS = new CANBus("Default Name");

    // === MAXIMUMS ===
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(4.85);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(2.5);

    static {
      shotHoodAngleMap.put(6.0, 16.0);
      shotHoodAngleMap.put(5.0, 16.0);

      shotHoodAngleMap.put(4.0, 17.0);

      shotHoodAngleMap.put(3.5, 16.0);
      shotHoodAngleMap.put(3.0, 10.0);
      shotHoodAngleMap.put(2.5, 6.0);
      shotHoodAngleMap.put(2.0, 3.0);
      shotHoodAngleMap.put(1.25, 0.0);

      // === SHOOTING VALUES ===
      shotFlywheelSpeedMap.put(6.0, 2600.0);
      shotFlywheelSpeedMap.put(5.0, 2550.0);

      shotFlywheelSpeedMap.put(4.0, 2500.0);

      shotFlywheelSpeedMap.put(3.5, 2325.0);
      shotFlywheelSpeedMap.put(3.0, 2200.0);
      shotFlywheelSpeedMap.put(2.5, 2100.0);
      shotFlywheelSpeedMap.put(2.0, 2000.0);
      shotFlywheelSpeedMap.put(1.25, 1900.0);

      // ARCED PASSING MAP
      // passHoodAngleMap.put(15.0, 20.0);
      // // passHoodAngleMap.put(5.0, 20.0); // TESTED
      // // passHoodAngleMap.put(4.0, 20.0);
      // // passHoodAngleMap.put(3.0, 20.0); // TESTED
      // // passHoodAngleMap.put(2.5, 20.0); // TESTED
      // // passHoodAngleMap.put(2.0, 20.0);
      // passHoodAngleMap.put(1.0, 20.0);
      // passHoodAngleMap.put(0.0, 20.0);

      // passFlywheelSpeedMap.put(15.0, 4500.0);
      // passFlywheelSpeedMap.put(9.0, 4000.0);
      // passFlywheelSpeedMap.put(7.0, 3500.0);
      // passFlywheelSpeedMap.put(5.0, 3000.0); // TESTED
      // passFlywheelSpeedMap.put(4.0, 2750.0);
      // passFlywheelSpeedMap.put(3.0, 2600.0); // TESTED
      // passFlywheelSpeedMap.put(2.5, 2500.0); // TESTED
      // passFlywheelSpeedMap.put(2.0, 2200.0);
      // passFlywheelSpeedMap.put(1.0, 2000.0);
      // passFlywheelSpeedMap.put(0.0, 2000.0);

      // AGGRESSIVE LOW ANGLE PASS MAP
      passHoodAngleMap.put(12.0, 40.0);
      passHoodAngleMap.put(9.0, 40.0);
      passHoodAngleMap.put(1.0, 40.0);
      passHoodAngleMap.put(0.0, 40.0);

      passFlywheelSpeedMap.put(12.0, 2800.0);
      passFlywheelSpeedMap.put(9.0, 2800.0);
      passFlywheelSpeedMap.put(6.0, 2600.0);
      passFlywheelSpeedMap.put(5.0, 2200.0); // TESTED
      passFlywheelSpeedMap.put(4.0, 2000.0);
      passFlywheelSpeedMap.put(3.0, 1700.0); // TESTED
      passFlywheelSpeedMap.put(2.5, 1500.0); // TESTED
      passFlywheelSpeedMap.put(2.0, 1500.0);
      passFlywheelSpeedMap.put(1.0, 1500.0);
      passFlywheelSpeedMap.put(0.0, 1500.0);

      timeOfFlightMap.put(0.0, 1.05);
      timeOfFlightMap.put(1.75, 1.05);
      timeOfFlightMap.put(2.05, 1.0);
      timeOfFlightMap.put(3.1, 1.05);
      timeOfFlightMap.put(4.8, 1.02);
    }
  }

  public static class CompBotConstants {
    // === SHOT CALCULATOR ===
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    public static final double HOOD_OFFSET = 2.0;

    public static final double INDEXER_TO_FLYWHEEL_SECONDS = 0.4;

    public static final double MIN_SHOT_DISTANCE_METERS = 1.25;
    public static final double MAX_SHOT_DISTANCE_METERS = 6.0;

    public static final double MIN_PASS_DISTANCE_METERS = 1.0;
    public static final double MAX_PASS_DISTANCE_METERS = 12.0;

    // === INTAKE ===
    public static final int INTAKE_PIVOT_ID = 14;
    public static final int LEFT_INTAKE_ROLLER_ID = 15;
    public static final int RIGHT_INTAKE_ROLLER_ID = 16;

    // === FLYWHEEL ===
    public static final int FLYWHEEL_RIGHT_ID = 18;
    public static final int FLYWHEEL_LEFT_ID = 19;

    // === FLYWHEEL KICKER ===
    public static final int FLYWHEEL_KICKER_ID = 20;

    // === HOPPER SENSOR ===
    public static final int HOPPER_SENSOR_ID = 21;

    // === HOPPER ===
    public static final int HOPPER_ROLLER_ID = 22;
    public static final int TWINDEXER_ID = 23;

    // === HOOD ===
    public static final int HOOD_ID = 24;

    // === LIMELIGHT ===
    public static final String LIMELIGHT_RIGHT = "limelight-right";
    public static final String LIMELIGHT_LEFT = "limelight-left";

    // === CANBUS ===
    public static final CANBus CANBUS = new CANBus("Default Name");

    // === MAXIMUMS ===
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(4.85);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(2.5);

    static {
      shotHoodAngleMap.put(6.0, 16.0);
      shotHoodAngleMap.put(5.0, 16.0);
      shotHoodAngleMap.put(4.5, 16.0);
      shotHoodAngleMap.put(4.0, 16.0);

      shotHoodAngleMap.put(3.5, 13.0);
      shotHoodAngleMap.put(3.0, 10.0);
      shotHoodAngleMap.put(2.5, 6.0);
      shotHoodAngleMap.put(2.0, 3.0);
      shotHoodAngleMap.put(1.25, 0.0);

      shotFlywheelSpeedMap.put(6.0, 2550.0);
      shotFlywheelSpeedMap.put(5.0, 2550.0);
      shotFlywheelSpeedMap.put(4.5, 2550.0);
      shotFlywheelSpeedMap.put(4.0, 2300.0);

      shotFlywheelSpeedMap.put(3.5, 2150.0);
      shotFlywheelSpeedMap.put(3.0, 2050.0);
      shotFlywheelSpeedMap.put(2.5, 1950.0);
      shotFlywheelSpeedMap.put(2.0, 1875.0);
      shotFlywheelSpeedMap.put(1.25, 1700.0);

      passHoodAngleMap.put(12.0, 40.0);
      passHoodAngleMap.put(9.0, 40.0);
      passHoodAngleMap.put(1.0, 40.0);
      passHoodAngleMap.put(0.0, 40.0);

      passFlywheelSpeedMap.put(12.0, 2400.0);
      passFlywheelSpeedMap.put(9.0, 2400.0);
      passFlywheelSpeedMap.put(7.0, 2400.0);
      passFlywheelSpeedMap.put(5.0, 2100.0);
      passFlywheelSpeedMap.put(4.0, 1900.0);
      passFlywheelSpeedMap.put(3.0, 1600.0);
      passFlywheelSpeedMap.put(2.5, 1400.0);
      passFlywheelSpeedMap.put(2.0, 1400.0);
      passFlywheelSpeedMap.put(1.0, 1400.0);
      passFlywheelSpeedMap.put(0.0, 1400.0);

      timeOfFlightMap.put(0.0, 1.05);
      timeOfFlightMap.put(1.75, 1.05);
      timeOfFlightMap.put(2.05, 1.0);
      timeOfFlightMap.put(3.1, 1.05);
      timeOfFlightMap.put(4.8, 1.02);
    }
  }

  public static class SimulationConstants {
    public static final double SIM_TICK_RATE_S = 0.02;

    // === INTAKE ===
    public static final int INTAKE_ROLLER_MOTOR = 30;
    public static final int INTAKE_ROLLER_SENSOR_PORT = 10;
    public static final int INTAKE_PIVOT_MOTOR = 15;

    // === HOPPER ===
    public static final int INDEXER_MOTOR = 31;

    // === FLYWHEEL ===
    public static final int FLYWHEEL_KICKER_MOTOR = 18;
    public static final int FLYWHEEL_KICKER_SENSOR_ID = 19;
    public static final int FLYWHEEL_MOTOR = 32;

    // === HOPPER ROLLER ===
    public static final int HOPPER_ROLLER_MOTOR = 35;

    // === HOOD ===
    public static final int HOOD_MOTOR = 34;

    // === MAXIMUMS ===
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(4.69);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(4.0);

    // === SHOT CALCULATOR ===
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotTimeOfFlightMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap passTimeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    public static final double INDEXER_TO_FLYWHEEL_SECONDS = 0.4;

    public static final double MIN_SHOT_DISTANCE_METERS = 0.0;
    public static final double MAX_SHOT_DISTANCE_METERS = 6.0;
    public static final double MIN_PASS_DISTANCE_METERS = 0.0;
    public static final double MAX_PASS_DISTANCE_METERS = 10.0;

    static {
      // === HUB SHOOTING VALUES (based on PracticeBot) ===
      shotHoodAngleMap.put(6.0, 18.0);
      shotHoodAngleMap.put(5.0, 18.0);
      shotHoodAngleMap.put(4.0, 15.0);
      shotHoodAngleMap.put(3.0, 6.0);
      shotHoodAngleMap.put(2.5, 4.0);
      shotHoodAngleMap.put(2.0, 2.0);
      shotHoodAngleMap.put(1.0, 0.0);
      shotHoodAngleMap.put(0.0, 0.0);

      shotFlywheelSpeedMap.put(6.0, 2500.0);
      shotFlywheelSpeedMap.put(5.0, 2500.0);
      shotFlywheelSpeedMap.put(4.0, 2250.0);
      shotFlywheelSpeedMap.put(3.0, 2250.0);
      shotFlywheelSpeedMap.put(2.5, 2150.0);
      shotFlywheelSpeedMap.put(2.0, 2000.0);
      shotFlywheelSpeedMap.put(1.0, 1800.0);
      shotFlywheelSpeedMap.put(0.0, 2000.0);

      shotTimeOfFlightMap.put(0.0, 0.1);
      shotTimeOfFlightMap.put(1.0, 0.15);
      shotTimeOfFlightMap.put(2.0, 0.2);
      shotTimeOfFlightMap.put(3.0, 0.3);
      shotTimeOfFlightMap.put(4.0, 0.4);
      shotTimeOfFlightMap.put(5.0, 0.5);
      shotTimeOfFlightMap.put(6.0, 0.6);

      // === PASSING VALUES (based on PracticeBot, tuned for longer distances) ===
      passHoodAngleMap.put(10.0, 30.0);
      passHoodAngleMap.put(8.0, 26.0);
      passHoodAngleMap.put(6.0, 22.0);
      passHoodAngleMap.put(4.0, 16.0);
      passHoodAngleMap.put(2.0, 10.0);

      passFlywheelSpeedMap.put(10.0, 4500.0);
      passFlywheelSpeedMap.put(8.0, 4000.0);
      passFlywheelSpeedMap.put(6.0, 3500.0);
      passFlywheelSpeedMap.put(4.0, 3000.0);
      passFlywheelSpeedMap.put(2.0, 2500.0);

      passTimeOfFlightMap.put(0.0, 0.15);
      passTimeOfFlightMap.put(2.0, 0.3);
      passTimeOfFlightMap.put(4.0, 0.5);
      passTimeOfFlightMap.put(6.0, 0.7);
      passTimeOfFlightMap.put(8.0, 0.9);
      passTimeOfFlightMap.put(10.0, 1.1);
    }
  }

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class Drivebase2025Constants {
    // === MAXIMUMS ===
    // TODO: Tune these once the 2025 drivebase is running. Free speed is ~4.58 m/s at 12 V
    // (see Drivebase2025.kSpeedAt12Volts); these are conservative starting values.
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(4.58);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(4.0);

    // === CANBUS ===
    // TODO: Confirm the 2025 drivebase CAN bus before running DRIVEBASE_2025. This is the Tuner X
    // generator placeholder ("Default Name"); keep it consistent with Drivebase2025.kCANBus, which
    // also needs its bus confirmed (upstream uses new CANBus("") / the roboRIO bus).
    public static final CANBus CANBUS = new CANBus("Default Name");

    // === PLACEHOLDER SHOOTING INFO ===
    // The 2025 drivebase has no shooter, so these maps are placeholders: the 2025 drivebase
    // never fires shooting logic. Kept only so the full repo wiring (SuperStructure, shot
    // calculators) constructs and logs without throwing.
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    static {
      shotHoodAngleMap.put(0.0, 0.0);
      shotFlywheelSpeedMap.put(0.0, 0.0);
      timeOfFlightMap.put(0.0, 0.0);
    }

    // === QUESTNAV POSE SEED ===
    // QuestNav is seeded to a fixed corner as a backup; QuestNav's AprilTag support may let it
    // self-locate instead. The seed is offset this far in from the far corner edges. TODO:
    // measure the Quest headset mount on the 2025 drivebase and use its real robot dimensions.
    public static final double QUEST_SEED_EDGE_MARGIN_METERS = 0.7;

    public static final double SHOOT_MIN_DISTANCE_METERS = 0.0;
    public static final double SHOOT_MAX_DISTANCE_METERS = 5.0;

    // === PATHPLANNER CONFIG ===
    // Geometric values mirror the generated Drivebase2025.java (wheel radius 2 in, drive gearing
    // 6.746031746031747, module offsets 11.375 in = 0.2886 m). NOTE: in that generated file the
    // FRONT modules are at NEGATIVE X (front = -X), so the PathPlanner module locations below use
    // the same sign convention. Verify the physical mounting before driving.
    public static final double WHEEL_RADIUS_METERS = 0.0508; // 2 inches
    public static final double MAX_DRIVE_SPEED_MPS = 4.58; // kSpeedAt12Volts
    public static final double DRIVE_GEARING = 6.746031746031747;
    public static final double MODULE_OFFSET_METERS = 11.375 * 0.0254; // 11.375 inches
    public static final double DRIVE_CURRENT_LIMIT_AMPS = 70.0; // supply limit from generated file

    // TODO: Measure the actual robot — these are placeholder starting values for the drivebase.
    public static final double MASS_KG = 30.0;
    public static final double MOI = 2.0;
    public static final double WHEEL_COF = 1.3;

    /**
     * Creates a hardcoded RobotConfig for the 2025 drivebase.
     *
     * <p>Geometric values mirror the generated Drivebase2025.java (note the negative-front-X
     * convention there). Mass/MOI/COF are placeholders — measure before the real auto runs.
     *
     * @return RobotConfig for the 2025 drivebase
     */
    public static RobotConfig createPathPlannerConfig() {
      ModuleConfig moduleConfig =
          new ModuleConfig(
              WHEEL_RADIUS_METERS,
              MAX_DRIVE_SPEED_MPS,
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1),
              DRIVE_GEARING,
              DRIVE_CURRENT_LIMIT_AMPS,
              1);

      return new RobotConfig(
          MASS_KG,
          MOI,
          moduleConfig,
          new Translation2d(-MODULE_OFFSET_METERS, MODULE_OFFSET_METERS), // Front Left
          new Translation2d(-MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS), // Front Right
          new Translation2d(MODULE_OFFSET_METERS, MODULE_OFFSET_METERS), // Back Left
          new Translation2d(MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS)); // Back Right
    }
  }

  public static class Drivebase2024Constants {
    // === MAXIMUMS ===
    // Free speed is ~5.76 m/s at 12 V (see Drivebase2024.kSpeedAt12Volts).
    public static final LinearVelocity maxSpeed = MetersPerSecond.of(5.76);
    public static final AngularVelocity maxAngularVelocity = RevolutionsPerSecond.of(4.0);

    // === CANBUS ===
    // The 2024 drivebase export puts every device on the roboRIO CAN bus.
    // TODO: CAN ID conflict - Drivebase2024 puts every swerve device on "rio" with IDs 1-13, so
    // kFrontRightSteerMotorId = 1 collides with IOConstants.PDH_CAN_ID = 1, which Robot.java
    // opens on "rio" for every real robot. Resolve before running DRIVEBASE_2024 (move swerve to
    // a CANivore bus, change the PDH CAN ID/bus for this robot type, or reassign the swerve CAN
    // IDs and regenerate).
    public static final CANBus CANBUS = RIO_CANBUS;

    // === PLACEHOLDER SHOOTING INFO ===
    // The 2024 drivebase has no shooter, so these maps are placeholders: this robot config
    // never fires shooting logic. Kept only so the full repo wiring (SuperStructure, shot
    // calculators) constructs and logs without throwing.
    public static final InterpolatingDoubleTreeMap shotHoodAngleMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap shotFlywheelSpeedMap =
        new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap timeOfFlightMap =
        new InterpolatingDoubleTreeMap();

    static {
      shotHoodAngleMap.put(0.0, 0.0);
      shotFlywheelSpeedMap.put(0.0, 0.0);
      timeOfFlightMap.put(0.0, 0.0);
    }

    // === QUESTNAV POSE SEED ===
    // QuestNav is seeded to a fixed corner as a backup; QuestNav's AprilTag support may let it
    // self-locate instead. The seed is offset this far in from the far corner edges. TODO:
    // measure the Quest headset mount on the 2024 drivebase and use its real robot dimensions.
    public static final double QUEST_SEED_EDGE_MARGIN_METERS = 0.7;

    public static final double SHOOT_MIN_DISTANCE_METERS = 0.0;
    public static final double SHOOT_MAX_DISTANCE_METERS = 5.0;

    // === PATHPLANNER CONFIG ===
    // Geometric values mirror the generated Drivebase2024.java (wheel radius 2 in, drive gearing
    // 5.357142857142857, module offsets 9.375 in = 0.2381 m). Unlike the 2025 generated file, the
    // 2024 export keeps FRONT modules at POSITIVE X. Verify before driving.
    public static final double WHEEL_RADIUS_METERS = 0.0508; // 2 inches (4 in wheel)
    public static final double MAX_DRIVE_SPEED_MPS = 5.76; // kSpeedAt12Volts
    public static final double DRIVE_GEARING = 5.357142857142857;
    public static final double MODULE_OFFSET_METERS = 9.375 * 0.0254; // 9.375 inches
    public static final double DRIVE_CURRENT_LIMIT_AMPS = 70.0; // supply limit from generated file

    // TODO: Measure the actual robot — these are placeholder starting values for the drivebase.
    public static final double MASS_KG = 30.0;
    public static final double MOI = 2.0;
    public static final double WHEEL_COF = 1.3;

    /**
     * Creates a hardcoded RobotConfig for the 2024 drivebase.
     *
     * <p>Geometric values mirror the generated Drivebase2024.java (front modules at positive X).
     * Mass/MOI/COF are placeholders — measure before the real auto runs.
     *
     * @return RobotConfig for the 2024 drivebase
     */
    public static RobotConfig createPathPlannerConfig() {
      ModuleConfig moduleConfig =
          new ModuleConfig(
              WHEEL_RADIUS_METERS,
              MAX_DRIVE_SPEED_MPS,
              WHEEL_COF,
              DCMotor.getKrakenX60Foc(1),
              DRIVE_GEARING,
              DRIVE_CURRENT_LIMIT_AMPS,
              1);

      return new RobotConfig(
          MASS_KG,
          MOI,
          moduleConfig,
          new Translation2d(MODULE_OFFSET_METERS, MODULE_OFFSET_METERS), // Front Left
          new Translation2d(MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS), // Front Right
          new Translation2d(-MODULE_OFFSET_METERS, MODULE_OFFSET_METERS), // Back Left
          new Translation2d(-MODULE_OFFSET_METERS, -MODULE_OFFSET_METERS)); // Back Right
    }
  }

  public static final class SerialAddressConstants {
    // NOTE: serial case is not consistent across roboRIO models, so these are kept exactly as each
    // RIO reports them. They are compared with String.equals in Constants.initRobotType(), so the
    // case is intentional and must match HALUtil.getSerialNumber() byte-for-byte. Do not normalize
    // one to look like the others: a case mismatch silently falls through to RobotType.COMPBOT and
    // would build the comp bot drivetrain and IO layers on that chassis.
    public static final String WOOD_SERIAL_ADDRESS = "032BE44A";
    public static final String COMP_SERIAL_ADDRESS = "025AE07E";
    public static final String PRACTICE_SERIAL_ADDRESS = "03260AD5";
    // Serial address of the 2025 drivebase RIO (from the AdvantageKit-Swerve-Training repo). The
    // lower-case letters are correct as reported by that RIO - see the case note above.
    // TODO: confirm this exact string against the physical 2025 drivebase RIO, and re-check it if
    // that RIO is ever swapped out.
    public static final String DRIVEBASE_2025_SERIAL_ADDRESS = "03126d42";
    // Serial address of the 2024 drivebase RIO (from the AdvantageKit-Swerve-Training repo).
    // TODO: confirm this exact string against the physical 2024 drivebase RIO, and re-check it if
    // that RIO is ever swapped out.
    public static final String DRIVEBASE_2024_SERIAL_ADDRESS = "03064DB8";
  }
}
