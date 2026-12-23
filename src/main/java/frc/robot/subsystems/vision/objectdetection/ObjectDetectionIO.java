package frc.robot.subsystems.vision.objectdetection;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

/** A camera that finds game pieces. The default methods do nothing, which is what replay needs. */
public interface ObjectDetectionIO {

  @AutoLog
  public static class ObjectDetectionIOInputs {
    public boolean connected = false;

    /**
     * When the newest frame was captured. It changes with every frame, even one with no objects.
     */
    public double frameTimestamp = 0.0;

    /** Everything found in the newest frame. */
    public Detection[] detections = new Detection[0];

    /** Frames processed per second, 0 while disconnected. */
    public double fps = 0.0;

    /** Time from capturing a frame to having its result, without the network. */
    public double latencyMs = Double.NaN;
  }

  /**
   * One object in the image.
   *
   * @param tx angle from the image center, positive right
   * @param ty angle from the image center, positive up
   * @param areaPercent how much of the image it covers, 0 to 100
   * @param classId which kind of object the model says it is, -1 if the pipeline doesn't say
   * @param confidence how sure the model is, 0 to 1, or -1 if the pipeline doesn't say
   */
  public static record Detection(
      Rotation2d tx, Rotation2d ty, double areaPercent, int classId, double confidence) {}

  public default void updateInputs(ObjectDetectionIOInputs inputs) {}
}
