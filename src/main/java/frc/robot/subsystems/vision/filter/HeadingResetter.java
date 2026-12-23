package frc.robot.subsystems.vision.filter;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.vision.VisionConstants.HeadingReset;
import frc.robot.subsystems.vision.io.VisionIO.ObservationType;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.io.VisionIO.YawObservation;
import java.util.ArrayDeque;
import java.util.Optional;

/**
 * Decides when the cameras know the robot's heading better than the gyro does. It collects how far
 * off our heading was in each really good frame, and only trusts them when many frames in a row
 * agree. Pure logic: everything it needs is passed in, so it can be tested and replayed.
 *
 * <p>All cameras share one instance, so two cameras that disagree cancel each other out.
 */
public final class HeadingResetter {
  /** What to do about the heading, for the log and dashboard. */
  public enum Status {
    /** Too few good frames in the last second. */
    NOT_ENOUGH_FRAMES,
    /** The good frames don't agree with each other. */
    FRAMES_DISAGREE,
    /** The cameras agree with our heading. */
    HEADING_OK,
    /** Our heading is off, but it was reset a moment ago. */
    WAITING,
    /** Our heading is off and should be reset now. */
    RESET_NEEDED
  }

  private record Sample(double timestamp, Rotation2d error) {}

  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private double lastResetTime = Double.NEGATIVE_INFINITY;

  /**
   * Why a measurement isn't good enough to set the heading, or empty if it is.
   *
   * @param yaw the heading solved from the tags in the same frame. Empty when there was only one
   *     tag or the heading came from the gyro, which would only compare the gyro with itself
   */
  public static Optional<String> rejectReason(
      PoseObservation observation, Optional<YawObservation> yaw, VisionFilter.Context context) {
    if (yaw.isEmpty() || observation.type() == ObservationType.MEGATAG_2) {
      return Optional.of("NoHeadingFromTags");
    }
    double maxDistance =
        observation.type() == ObservationType.PHOTONVISION
            ? HeadingReset.MAX_DISTANCE_PHOTONVISION
            : HeadingReset.MAX_DISTANCE_LIMELIGHT;
    if (yaw.get().secondClosestTagDistance() > maxDistance) {
      return Optional.of("TooFar");
    }
    // The robot is on the floor, so a solve that puts it elsewhere is a bad one
    var rotation = observation.pose().getRotation();
    if (Math.abs(observation.pose().getZ()) > HeadingReset.MAX_HEIGHT_ERROR
        || Math.toDegrees(Math.hypot(rotation.getX(), rotation.getY()))
            > HeadingReset.MAX_TILT_DEGREES) {
      return Optional.of("NotOnFloor");
    }
    if (context.disturbed()) {
      return Optional.of("Disturbed");
    }
    if (Math.abs(Math.toDegrees(context.yawRateRadPerSec()))
        > HeadingReset.MAX_YAW_RATE_DEG_PER_SEC) {
      return Optional.of("TurningTooFast");
    }
    if (context.linearSpeedMetersPerSec() > HeadingReset.MAX_SPEED) {
      return Optional.of("DrivingTooFast");
    }
    return Optional.empty();
  }

  /**
   * Adds a good measurement.
   *
   * @param timestamp when the frame was captured, seconds
   * @param error the camera's heading minus our heading at that moment
   */
  public void add(double timestamp, Rotation2d error) {
    samples.add(new Sample(timestamp, error));
  }

  /**
   * Starts over. Call when something else set the heading: the measurements are about the old one,
   * and so is the wait since the last reset.
   */
  public void clear() {
    samples.clear();
    lastResetTime = Double.NEGATIVE_INFINITY;
  }

  /** Call after resetting the heading. */
  public void onReset(double now) {
    clear();
    lastResetTime = now;
  }

  /** Call every loop. */
  public Status update(double now, boolean enabled) {
    samples.removeIf(sample -> now - sample.timestamp() > HeadingReset.WINDOW_SECONDS);
    if (samples.size() < HeadingReset.MIN_FRAMES) {
      return Status.NOT_ENOUGH_FRAMES;
    }
    if (error().isEmpty()) {
      return Status.FRAMES_DISAGREE;
    }
    double minError =
        enabled ? HeadingReset.MIN_ERROR_ENABLED_DEGREES : HeadingReset.MIN_ERROR_DISABLED_DEGREES;
    if (Math.abs(error().get().getDegrees()) < minError) {
      return Status.HEADING_OK;
    }
    return now - lastResetTime < HeadingReset.COOLDOWN_SECONDS
        ? Status.WAITING
        : Status.RESET_NEEDED;
  }

  /**
   * How far to turn our heading to match the cameras. Empty when there are too few frames or they
   * don't agree.
   */
  public Optional<Rotation2d> error() {
    if (samples.size() < HeadingReset.MIN_FRAMES) {
      return Optional.empty();
    }
    // Averaged as directions, so 179 and -179 degrees average to 180 and not 0
    double cos = 0.0;
    double sin = 0.0;
    for (Sample sample : samples) {
      cos += sample.error().getCos();
      sin += sample.error().getSin();
    }
    if (Math.hypot(cos, sin) < 1e-6) {
      return Optional.empty(); // They point in opposite directions
    }
    Rotation2d average = new Rotation2d(cos, sin);
    boolean agree =
        samples.stream()
            .allMatch(
                sample ->
                    Math.abs(sample.error().minus(average).getDegrees())
                        <= HeadingReset.MAX_SPREAD_DEGREES);
    return agree ? Optional.of(average) : Optional.empty();
  }
}
