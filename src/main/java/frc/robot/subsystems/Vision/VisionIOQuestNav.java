// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants;
import gg.questnav.questnav.PoseFrame;

/**
 * Vision IO layer for a Meta Quest headset running QuestNav.
 *
 * <p>QuestNav publishes field-relative poses over NetworkTables at a high rate. This IO converts
 * Quest poses into robot poses and reports them as {@link PoseObservationType#QUESTNAV}
 * observations. It also owns the Quest-specific tracking and battery alerts; connection alerting is
 * handled by {@link Vision}.
 */
public class VisionIOQuestNav implements VisionIO {
  private static final String NAME = "QuestNav";

  private static final int LOW_BATTERY_THRESHOLD_PERCENT = 20;

  /**
   * End-to-end capture-to-robot latency of a Quest pose frame, in seconds.
   *
   * <p>{@link PoseFrame#dataTimestamp()} is the NetworkTables <em>reception</em> time on the
   * roboRIO, not the time the headset actually captured the pose. On real hardware the Quest VIO
   * pipeline plus the NetworkTables hop adds roughly 30-80 ms (55 ms is used as the nominal
   * midpoint). Feeding reception time straight into the pose estimator makes a stale pose look
   * current, which biases the estimate while the robot is translating or rotating.
   *
   * <p>{@code inputs.deviceLatencyMs} ({@link gg.questnav.questnav.QuestNav#getLatency()}) only
   * covers the NetworkTables transport, so it under-reports the full offset - it is not a
   * substitute for this constant.
   *
   * <p>TODO: measure the real capture-to-robot latency on the robot once QuestNav is running (log
   * the spread between consecutive {@code dataTimestamp()} values and the robot loop time, and
   * compare {@link PoseFrame#dataTimestamp()} against a tag-based camera observing the same motion)
   * and replace this nominal value with the measured one.
   */
  private static final double CAPTURE_TO_ROBOT_LATENCY_SECONDS = 0.055;

  private final gg.questnav.questnav.QuestNav questNav = new gg.questnav.questnav.QuestNav();
  private final Transform3d robotToQuest = Constants.ROBOT_TO_QUEST;

  private final Alert trackingLostAlert = new Alert("QuestNav tracking lost!", AlertType.kWarning);
  private final Alert lowBatteryAlert = new Alert("QuestNav battery low!", AlertType.kWarning);

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // Must be called every loop to process command responses and fire callbacks.
    questNav.commandPeriodic();

    boolean connected = questNav.isConnected();
    boolean tracking = connected && questNav.isTracking();
    int batteryPercent = questNav.getBatteryPercent().orElse(-1);

    trackingLostAlert.set(connected && !tracking);
    lowBatteryAlert.set(
        connected && batteryPercent >= 0 && batteryPercent <= LOW_BATTERY_THRESHOLD_PERCENT);

    inputs.connected = connected;
    inputs.hasTarget = false;
    inputs.pipeline = 0;
    inputs.primaryTagId = -1;
    inputs.tagCount = 0;
    inputs.observationCount = 0;
    inputs.batteryPercent = batteryPercent;
    inputs.deviceLatencyMs = questNav.getLatency();

    // getAllUnreadPoseFrames() drains the queue oldest-first and consumes every frame, so the loop
    // must visit all of them: keeping the first MAX_POSE_OBSERVATIONS would discard the newest
    // poses. Once the buffer is full, shift left so the retained window stays oldest to newest.
    for (PoseFrame frame : questNav.getAllUnreadPoseFrames()) {
      if (!frame.isTracking() || !connected) {
        continue;
      }

      Pose3d robotPose = frame.questPose3d().transformBy(robotToQuest.inverse());
      if (!isFinite(robotPose.toPose2d())) {
        continue;
      }

      // Shift the reception timestamp back by the nominal capture latency so the pose estimator
      // associates this pose with the robot state it was actually captured at.
      double captureTimestamp = frame.dataTimestamp() - CAPTURE_TO_ROBOT_LATENCY_SECONDS;

      PoseObservation observation =
          new PoseObservation(
              captureTimestamp, robotPose, 0.0, 0, 0.0, PoseObservationType.QUESTNAV);

      if (inputs.observationCount < MAX_POSE_OBSERVATIONS) {
        inputs.poseObservations[inputs.observationCount++] = observation;
      } else {
        System.arraycopy(
            inputs.poseObservations, 1, inputs.poseObservations, 0, MAX_POSE_OBSERVATIONS - 1);
        inputs.poseObservations[MAX_POSE_OBSERVATIONS - 1] = observation;
      }
    }
  }

  @Override
  public void setPose(Pose2d robotPose) {
    questNav.setPose(new Pose3d(robotPose).transformBy(robotToQuest));
  }

  @Override
  public String getName() {
    return NAME;
  }

  private static boolean isFinite(Pose2d pose) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }
}
