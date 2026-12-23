package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.dashboard.VisionDashboard;
import frc.robot.DashboardOverrides;
import frc.robot.RobotState;
import frc.robot.RobotState.LimelightYawObservation;
import frc.robot.subsystems.vision.filter.HeadingResetter;
import frc.robot.subsystems.vision.filter.VisionFilter;
import frc.robot.subsystems.vision.io.VisionIO;
import frc.robot.subsystems.vision.io.VisionIO.ObservationType;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.io.VisionIO.YawObservation;
import frc.robot.subsystems.vision.io.VisionIOInputsAutoLogged;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {

  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private Alert[] visionAlerts;
  private final VisionConsumer consumer;
  private final VisionFilter.InnovationGate[] gates;

  private final VisionDashboard dashboard = new VisionDashboard();
  private final HeadingResetter headingResetter = new HeadingResetter();
  private int lastPoseResetCount = RobotState.mInstance.getPoseResetCount();
  private int headingResets = 0;

  List<Pose3d> allTagPoses, allRobotPoses, allRobotPosesAccepted, allRobotPosesRejected;
  List<Pose3d> tagPoses, robotPoses, robotPosesAccepted, robotPosesRejected;

  public Vision(VisionConsumer consumer, VisionIO... io) {
    this.consumer = consumer;
    this.io = io;
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    this.gates = new VisionFilter.InnovationGate[io.length];
    for (int i = 0; i < io.length; i++) {
      gates[i] = new VisionFilter.InnovationGate();
    }

    this.visionAlerts = new Alert[io.length];
    for (int i = 0; i < io.length; i++)
      visionAlerts[i] =
          new Alert("Vision camera " + io[i].getName() + " is disconnected!", AlertType.kWarning);
  }

  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      // Records the camera data, or in replay overwrites it from the log. Logic below must only
      // read inputs[i].
      Logger.processInputs("Vision/" + io[i].getName(), inputs[i]);
      for (var yaw : inputs[i].yawObservations) {
        RobotState.mInstance.addLimelightYawObservation(
            new LimelightYawObservation(yaw.yaw(), yaw.timestamp()));
      }
    }

    // Initialize logging values
    allTagPoses = new LinkedList<>();
    allRobotPoses = new LinkedList<>();
    allRobotPosesAccepted = new LinkedList<>();
    allRobotPosesRejected = new LinkedList<>();

    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // Per-camera logging values, fresh for each camera so logs don't mix cameras
      tagPoses = new LinkedList<>();
      robotPoses = new LinkedList<>();
      robotPosesAccepted = new LinkedList<>();
      robotPosesRejected = new LinkedList<>();

      visionAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = APRIL_TAG_LAYOUT.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }
      // Loop over pose observations
      List<String> rejectReasons = new ArrayList<>();
      List<Double> acceptedLinearStdDevs = new ArrayList<>();
      double cameraFactor =
          cameraIndex < Filter.CAMERA_STD_DEV_FACTORS.length
              ? Filter.CAMERA_STD_DEV_FACTORS[cameraIndex]
              : 1.0;
      for (var observation : inputs[cameraIndex].poseObservations) {
        VisionFilter.Context context = context(observation, inputs[cameraIndex].disturbed);
        Pose2d visionPose = observation.pose().toPose2d();

        // Check whether to reject pose
        Optional<String> rejectReason = VisionFilter.rejectReason(observation, context);
        // Taken on the bump: the camera was tilted and MegaTag2 assumes it wasn't
        if (rejectReason.isEmpty() && RobotState.mInstance.wasTiltedAt(observation.timestamp())) {
          rejectReason = Optional.of("Tilted");
        }
        VisionFilter.StdDevs stdDevs = VisionFilter.stdDevs(observation, cameraFactor, context);
        if (rejectReason.isEmpty()
            && !gates[cameraIndex].accept(
                visionPose,
                RobotState.mInstance.getEstimatedPoseAtTimestamp(observation.timestamp()),
                stdDevs.linear(),
                context.enabled())) {
          rejectReason = Optional.of("FarFromEstimate");
        }

        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectReason.isPresent()) {
          robotPosesRejected.add(observation.pose());
          rejectReasons.add(observation.type() + ":" + rejectReason.get());
          dashboard.positionRejected(rejectReason.get());
          continue;
        }
        robotPosesAccepted.add(observation.pose());
        dashboard.positionAccepted();
        acceptedLinearStdDevs.add(stdDevs.linear());
        // Plain numbers for tools/fit_vision_stddev.py (export to CSV from AdvantageScope)
        String calibration = "Vision/Camera" + cameraIndex + "/Calibration/";
        Logger.recordOutput(calibration + "Timestamp", observation.timestamp());
        Logger.recordOutput(calibration + "X", observation.pose().getX());
        Logger.recordOutput(calibration + "Y", observation.pose().getY());
        Logger.recordOutput(calibration + "Distance", observation.averageTagDistance());
        Logger.recordOutput(calibration + "TagCount", observation.tagCount());
        Logger.recordOutput(
            calibration + "Megatag2", observation.type() == ObservationType.MEGATAG_2);

        // send to pose estimator
        consumer.accept(
            visionPose,
            observation.timestamp(),
            VecBuilder.fill(stdDevs.linear(), stdDevs.linear(), stdDevs.angular()));
      }
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/RejectReasons", rejectReasons.toArray(new String[0]));
      Logger.recordOutput(
          "Vision/Camera" + cameraIndex + "/AcceptedLinearStdDevs",
          acceptedLinearStdDevs.stream().mapToDouble(Double::doubleValue).toArray());

      // Log camera datadata
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/TagPoses",
          tagPoses.toArray(new Pose3d[tagPoses.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesAccepted",
          robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesRejected",
          robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput(
        "Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));

    for (int i = 0; i < io.length; i++) {
      dashboard.updateCamera(
          io[i].getName(),
          inputs[i].connected,
          inputs[i].tagIds.length,
          inputs[i].fps,
          inputs[i].cpuTempCelsius);
    }
    dashboard.updatePosition();
    updateHeadingReset();
  }

  /** Resets the heading if the cameras are sure it is wrong, see {@link HeadingResetter}. */
  private void updateHeadingReset() {
    // Someone else set the heading, so what was measured before is about the old one
    int poseResetCount = RobotState.mInstance.getPoseResetCount();
    if (poseResetCount != lastPoseResetCount) {
      lastPoseResetCount = poseResetCount;
      headingResetter.clear();
    }

    List<String> rejectReasons = new ArrayList<>();
    for (var input : inputs) {
      for (var observation : input.poseObservations) {
        Optional<YawObservation> yaw =
            Arrays.stream(input.yawObservations)
                .filter(y -> y.timestamp() == observation.timestamp())
                .findFirst();
        Optional<String> rejectReason =
            HeadingResetter.rejectReason(observation, yaw, context(observation, input.disturbed));
        if (rejectReason.isEmpty() && RobotState.mInstance.wasTiltedAt(observation.timestamp())) {
          rejectReason = Optional.of("Tilted");
        }
        if (rejectReason.isPresent()) {
          rejectReasons.add(rejectReason.get());
          continue;
        }
        RobotState.mInstance
            .getEstimatedPoseAtTimestamp(observation.timestamp())
            .ifPresent(
                estimate ->
                    headingResetter.add(
                        observation.timestamp(),
                        observation
                            .pose()
                            .getRotation()
                            .toRotation2d()
                            .minus(estimate.getRotation())));
      }
    }

    double now = Timer.getFPGATimestamp();
    var status = headingResetter.update(now, DriverStation.isEnabled());
    // Logged before resetting, so the log shows the error that caused it
    Logger.recordOutput("Vision/HeadingReset/Status", status);
    Logger.recordOutput(
        "Vision/HeadingReset/ErrorDegrees",
        headingResetter.error().map(Rotation2d::getDegrees).orElse(Double.NaN));
    Logger.recordOutput("Vision/HeadingReset/RejectReasons", rejectReasons.toArray(new String[0]));
    if (status == HeadingResetter.Status.RESET_NEEDED
        && DashboardOverrides.AUTO_HEADING_RESET.get()
        && !DashboardOverrides.DISABLE_VISION.get()) {
      resetHeading();
    }
    Logger.recordOutput("Vision/HeadingReset/Count", headingResets);
  }

  /**
   * Sets the robot's angle from the cameras now, even if the error is small or it was just reset.
   * It still needs enough good frames that agree.
   *
   * @return whether the angle was reset
   */
  public boolean resetHeading() {
    Optional<Rotation2d> error = headingResetter.error();
    if (error.isEmpty()) {
      return false;
    }
    RobotState.mInstance.turnEstimate(error.get());
    headingResetter.onReset(Timer.getFPGATimestamp());
    headingResets++;
    return true;
  }

  public boolean allCamerasConnected() {
    for (var input : inputs) {
      if (!input.connected) return false;
    }
    return true;
  }

  public int getCameraCount() {
    return io.length;
  }

  public String getCameraName(int cameraIndex) {
    return io[cameraIndex].getName();
  }

  /** Whether this camera saw at least one tag this loop. */
  public boolean cameraSeesTag(int cameraIndex) {
    return inputs[cameraIndex].tagIds.length > 0;
  }

  private static VisionFilter.Context context(PoseObservation observation, boolean disturbed) {
    ChassisSpeeds speeds = RobotState.mInstance.getRobotVelocity();
    return new VisionFilter.Context(
        DriverStation.isEnabled(),
        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond),
        RobotState.mInstance.getGyroYawRateRadPerSec(),
        Timer.getFPGATimestamp() - observation.timestamp(),
        disturbed);
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
