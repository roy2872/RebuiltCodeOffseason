package frc.robot.subsystems.vision.io;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIO {

  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;
    public TargetObservation latestTargetObservation =
        new TargetObservation(new Rotation2d(), new Rotation2d());
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];
    // Robot headings solved from several tags and not from the gyro. HeadingResetter decides which
    // are good enough to use
    public YawObservation[] yawObservations = new YawObservation[0];
    // Robot motion is unpredictable (pushed, wheels slipping), from the crop controller
    public boolean disturbed = false;

    // Camera performance. NaN when the camera doesn't report it.
    /** Frames processed per second, 0 while disconnected. */
    public double fps = 0.0;

    /** Time from capturing a frame to having its result, without the network. */
    public double latencyMs = Double.NaN;

    /** CPU use of the computer the camera runs on, 0 to 100. */
    public double cpuUsagePercent = Double.NaN;

    public double cpuTempCelsius = Double.NaN;
  }

  // record visionIOData(
  //   boolean connected,
  //   TargetObservation latestTargetObservation,
  //   PoseObservation[] poseObservations,
  //   int[] tagIds
  // ){}

  public default void updateInputs(VisionIOInputs inputs) {}

  public default String getName() {
    return null;
  }

  public static record TargetObservation(Rotation2d tx, Rotation2d ty) {}

  /**
   * @param secondClosestTagDistance meters. At least two tags are this close or closer
   */
  public static record YawObservation(
      double timestamp, Rotation2d yaw, double secondClosestTagDistance) {}

  /** How a pose was solved, which decides how far it can be trusted. */
  public static enum ObservationType {
    /** Limelight full 3D solve: heading included, single tags can flip. */
    MEGATAG_1,
    /** Limelight solve using the robot's gyro heading: no heading, but stable with one tag. */
    MEGATAG_2,
    /** PhotonVision solve (multi-tag or single-tag strategies): heading included. */
    PHOTONVISION
  }

  /**
   * @param ambiguity worst single-tag ambiguity among the tags used (0 when not meaningful)
   * @param onEdgePercentage how close the outermost tag is to the image border: 0 center, 1 edge
   */
  public static record PoseObservation(
      double timestamp,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistance,
      double minimumTagDistance,
      double measurementFOM,
      double onEdgePercentage,
      ObservationType type) {}
}
