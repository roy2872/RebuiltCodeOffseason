package frc.robot.subsystems.vision.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.camera.CameraConfig;
import frc.robot.subsystems.vision.camera.VisionRoiController;
import frc.robot.subsystems.vision.filter.HeadingResetter.Status;
import frc.robot.subsystems.vision.io.VisionIO;
import frc.robot.subsystems.vision.io.VisionIO.ObservationType;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.io.VisionIO.YawObservation;
import frc.robot.subsystems.vision.io.VisionIOLimelight;
import java.util.Optional;
import org.junit.jupiter.api.Test;

/** The angle is only reset on really good measurements, and only when it is needed. */
class HeadingResetterTest {
  private static final VisionFilter.Context STILL =
      new VisionFilter.Context(true, 0.0, 0.0, 0.03, false);

  private final HeadingResetter resetter = new HeadingResetter();

  @Test
  void needsTwoTagsCloseEnoughForTheCameraType() {
    assertEquals(Optional.empty(), rejectReason(ObservationType.PHOTONVISION, 2.9));
    assertEquals(Optional.of("TooFar"), rejectReason(ObservationType.PHOTONVISION, 3.1));
    assertEquals(Optional.empty(), rejectReason(ObservationType.MEGATAG_1, 3.9));
    assertEquals(Optional.of("TooFar"), rejectReason(ObservationType.MEGATAG_1, 4.1));
  }

  /** Those would compare the gyro with itself. */
  @Test
  void ignoresHeadingsThatCameFromTheGyro() {
    assertEquals(Optional.of("NoHeadingFromTags"), rejectReason(ObservationType.MEGATAG_2, 1.0));
    assertEquals(
        Optional.of("NoHeadingFromTags"),
        HeadingResetter.rejectReason(
            observation(ObservationType.PHOTONVISION, 0.0), Optional.empty(), STILL));
  }

  /** A tag across the field doesn't spoil two close ones, and one close tag isn't enough. */
  @Test
  void limelightReportsItsSecondClosestTag() {
    HAL.initialize(500, 0);
    CameraConfig config = VisionConstants.Cameras.TSACHI;
    VisionIO io =
        new VisionIOLimelight(
            config,
            VisionIOLimelight.Options.DEFAULT,
            () -> Rotation2d.kZero,
            () -> new VisionRoiController.RobotMotion(0.0, 0.0, 0.0, 0.0));
    NetworkTableInstance.getDefault()
        .getTable(config.name())
        .getEntry("botpose_wpiblue")
        .setDoubleArray(
            new double[] {
              // x, y, z, roll, pitch, yaw, latency, tag count, span, average distance, area
              3.0,
              4.0,
              0.0,
              0.0,
              0.0,
              90.0,
              20.0,
              3.0,
              1.0,
              5.0,
              1.0,
              // id, tx, ty, area, distance to camera, distance to robot, ambiguity
              25.0,
              0.0,
              0.0,
              1.0,
              9.0,
              9.0,
              0.0,
              26.0,
              0.0,
              0.0,
              1.0,
              1.0,
              1.0,
              0.0,
              21.0,
              0.0,
              0.0,
              1.0,
              3.5,
              3.5,
              0.0
            });
    var inputs = new VisionIO.VisionIOInputs();
    io.updateInputs(inputs);

    assertEquals(1, inputs.yawObservations.length);
    YawObservation yaw = inputs.yawObservations[0];
    assertEquals(90.0, yaw.yaw().getDegrees(), 1e-6);
    assertEquals(3.5, yaw.secondClosestTagDistance(), 1e-6);
    // Vision matches the two by timestamp
    assertEquals(yaw.timestamp(), inputs.poseObservations[0].timestamp());
    assertEquals(
        Optional.empty(),
        HeadingResetter.rejectReason(inputs.poseObservations[0], Optional.of(yaw), STILL));
  }

  @Test
  void needsACalmRobotOnTheFloor() {
    var good = observation(ObservationType.MEGATAG_1, 0.0);
    assertEquals(
        Optional.of("TurningTooFast"),
        HeadingResetter.rejectReason(
            good, yaw(2.0), new VisionFilter.Context(true, 0.0, 2.0, 0.03, false)));
    assertEquals(
        Optional.of("DrivingTooFast"),
        HeadingResetter.rejectReason(
            good, yaw(2.0), new VisionFilter.Context(true, 3.0, 0.0, 0.03, false)));
    assertEquals(
        Optional.of("Disturbed"),
        HeadingResetter.rejectReason(
            good, yaw(2.0), new VisionFilter.Context(true, 0.0, 0.0, 0.03, true)));
    assertEquals(
        Optional.of("NotOnFloor"),
        HeadingResetter.rejectReason(observation(ObservationType.MEGATAG_1, 0.5), yaw(2.0), STILL));
  }

  @Test
  void resetsOnlyAfterEnoughFrames() {
    addFrames(0.0, 5, 6.0);
    assertEquals(Status.NOT_ENOUGH_FRAMES, resetter.update(0.1, true));
    addFrames(0.1, 5, 6.0);
    assertEquals(Status.RESET_NEEDED, resetter.update(0.2, true));
    assertEquals(6.0, resetter.error().orElseThrow().getDegrees(), 1e-6);
    // Old frames stop counting
    assertEquals(Status.NOT_ENOUGH_FRAMES, resetter.update(3.0, true));
  }

  @Test
  void leavesASmallErrorAlone() {
    addFrames(0.0, 10, 1.5);
    assertEquals(Status.HEADING_OK, resetter.update(0.2, true));
    // Before the match there is time to be exact
    assertEquals(Status.RESET_NEEDED, resetter.update(0.2, false));
  }

  @Test
  void doesNothingWhenFramesDisagree() {
    addFrames(0.0, 10, 6.0);
    addFrames(0.0, 1, 20.0);
    assertEquals(Status.FRAMES_DISAGREE, resetter.update(0.2, true));
    assertEquals(Optional.empty(), resetter.error());
  }

  @Test
  void waitsBetweenResets() {
    addFrames(0.0, 10, 6.0);
    assertEquals(Status.RESET_NEEDED, resetter.update(0.2, true));
    resetter.onReset(0.2);
    assertEquals(Status.NOT_ENOUGH_FRAMES, resetter.update(0.2, true));
    addFrames(1.0, 10, 6.0);
    assertEquals(Status.WAITING, resetter.update(1.2, true));
    addFrames(6.0, 10, 6.0);
    assertEquals(Status.RESET_NEEDED, resetter.update(6.2, true));
  }

  @Test
  void averagesAcrossHalfATurn() {
    addFrames(0.0, 5, 179.0);
    addFrames(0.1, 5, -179.0);
    assertEquals(Status.RESET_NEEDED, resetter.update(0.2, true));
    assertEquals(180.0, Math.abs(resetter.error().orElseThrow().getDegrees()), 1e-6);
  }

  private void addFrames(double start, int count, double errorDegrees) {
    for (int i = 0; i < count; i++) {
      resetter.add(start + i * 0.02, Rotation2d.fromDegrees(errorDegrees));
    }
  }

  private static Optional<String> rejectReason(ObservationType type, double secondClosestTag) {
    return HeadingResetter.rejectReason(observation(type, 0.0), yaw(secondClosestTag), STILL);
  }

  private static Optional<YawObservation> yaw(double secondClosestTag) {
    return Optional.of(new YawObservation(0.0, Rotation2d.kZero, secondClosestTag));
  }

  /** The average distance is large, as when tags across the field are also in view. */
  private static PoseObservation observation(ObservationType type, double height) {
    return new PoseObservation(
        0.0, new Pose3d(5.0, 4.0, height, Rotation3d.kZero), 0.0, 3, 8.0, 1.0, 0.1, 0.0, type);
  }
}
