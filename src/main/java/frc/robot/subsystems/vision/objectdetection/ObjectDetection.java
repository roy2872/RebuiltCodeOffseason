package frc.robot.subsystems.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FieldConstants;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.littletonrobotics.junction.Logger;

/**
 * Finds where the fuel is on the field with an object detection camera.
 *
 * <p>One camera can't measure distance, so fuel is assumed to lie on the floor: its position is
 * where the line from the camera reaches fuel height. Fuel in the air or on top of other fuel shows
 * up farther away than it is.
 */
public class ObjectDetection extends SubsystemBase {
  private static final double FUEL_RADIUS = FieldConstants.fuelDiameter / 2.0;
  // Fuel against the wall may land slightly outside
  private static final double FIELD_MARGIN = 0.25; // m

  /** One fuel on the field, in blue alliance coordinates. */
  public record DetectedFuel(Translation2d position, double confidence, double timestamp) {}

  private final ObjectDetectionConfig config;
  private final ObjectDetectionIO io;
  private final ObjectDetectionIOInputsAutoLogged inputs = new ObjectDetectionIOInputsAutoLogged();
  private final DoubleFunction<Optional<Pose2d>> robotPoseAt;
  private final Alert disconnectedAlert;

  private double lastFrameTimestamp = 0.0;
  private List<DetectedFuel> fuel = List.of();
  private List<Pose3d> cameraToFuel = List.of();

  /**
   * @param robotPoseAt estimated robot pose at a timestamp in seconds. Empty skips the frame, for
   *     when the pose is unknown or the robot was tilted
   */
  public ObjectDetection(
      ObjectDetectionConfig config,
      ObjectDetectionIO io,
      DoubleFunction<Optional<Pose2d>> robotPoseAt) {
    this.config = config;
    this.io = io;
    this.robotPoseAt = robotPoseAt;
    disconnectedAlert =
        new Alert(
            "Object detection camera " + config.name() + " is disconnected!", AlertType.kWarning);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("ObjectDetection/" + config.name(), inputs);
    disconnectedAlert.set(!inputs.connected);

    if (inputs.connected && inputs.frameTimestamp != lastFrameTimestamp) {
      lastFrameTimestamp = inputs.frameTimestamp;
      // The robot has moved since the frame was captured, so use where it was then
      robotPoseAt.apply(inputs.frameTimestamp).ifPresent(this::locateFuel);
    }
    if (!fuel.isEmpty()
        && Timer.getFPGATimestamp() - fuel.get(0).timestamp()
            > VisionConstants.FuelDetection.STALE_SECONDS) {
      fuel = List.of();
    }

    Logger.recordOutput(
        "ObjectDetection/" + config.name() + "/FuelPositions",
        fuel.stream()
            .map(f -> new Translation3d(f.position().getX(), f.position().getY(), FUEL_RADIUS))
            .toArray(Translation3d[]::new));
    updateCameraToFuel();
  }

  /** Starts from where the camera is now, so the lines stay on the robot while it drives. */
  private void updateCameraToFuel() {
    List<Pose3d> path = new ArrayList<>();
    Optional<Pose2d> robotPose =
        fuel.isEmpty() ? Optional.empty() : robotPoseAt.apply(Timer.getFPGATimestamp());
    if (robotPose.isPresent()) {
      Pose3d camera = new Pose3d(robotPose.get()).transformBy(config.robotToCamera());
      path.add(camera);
      for (DetectedFuel f : fuel) {
        path.add(
            new Pose3d(f.position().getX(), f.position().getY(), FUEL_RADIUS, Rotation3d.kZero));
        path.add(camera);
      }
    }
    cameraToFuel = List.copyOf(path);
    // Field positions, because AdvantageScope draws everything relative to the field
    Logger.recordOutput(
        "ObjectDetection/" + config.name() + "/CameraToFuel", path.toArray(Pose3d[]::new));
  }

  private void locateFuel(Pose2d robotPose) {
    List<DetectedFuel> located = new ArrayList<>();
    for (var detection : inputs.detections) {
      // -1 means the pipeline doesn't report it
      if (detection.classId() >= 0 && detection.classId() != config.classId()) continue;
      if (detection.confidence() >= 0 && detection.confidence() < config.minConfidence()) continue;

      floorPosition(
              robotPose,
              config.robotToCamera(),
              detection.tx(),
              detection.ty(),
              FUEL_RADIUS,
              config.maxDistanceMeters())
          .filter(ObjectDetection::isOnField)
          .ifPresent(
              position ->
                  located.add(
                      new DetectedFuel(position, detection.confidence(), inputs.frameTimestamp)));
    }
    fuel = List.copyOf(located);
  }

  /** Fuel in the newest frame. Empty when there is none or the camera stopped sending frames. */
  public List<DetectedFuel> getFuel() {
    return fuel;
  }

  /**
   * One path on the field that goes from the camera to each fuel and back, so drawing it gives a
   * line to every fuel. Empty when there is none.
   */
  public List<Pose3d> getCameraToFuel() {
    return cameraToFuel;
  }

  /** The detected fuel closest to a point on the field, such as the robot. */
  public Optional<DetectedFuel> getClosestFuel(Translation2d point) {
    return fuel.stream().min(Comparator.comparingDouble(f -> f.position().getDistance(point)));
  }

  public boolean isConnected() {
    return inputs.connected;
  }

  /**
   * Where the line from the camera through an object reaches the object's height.
   *
   * @param tx angle from the image center, positive right
   * @param ty angle from the image center, positive up
   * @param objectHeight height of the object's center above the floor, meters
   * @param maxDistance farthest floor distance from the camera to accept, meters
   * @return the field position, or empty if the line doesn't get there within maxDistance
   */
  static Optional<Translation2d> floorPosition(
      Pose2d robotPose,
      Transform3d robotToCamera,
      Rotation2d tx,
      Rotation2d ty,
      double objectHeight,
      double maxDistance) {
    Pose3d camera = new Pose3d(robotPose).transformBy(robotToCamera);
    // WPILib rotations are positive left and down, the opposite of tx and ty
    Translation3d direction =
        new Translation3d(1.0, 0.0, 0.0)
            .rotateBy(new Rotation3d(0.0, -ty.getRadians(), -tx.getRadians()))
            .rotateBy(camera.getRotation());
    double drop = objectHeight - camera.getZ();
    if (direction.getZ() == 0.0 || drop / direction.getZ() <= 0.0) {
      return Optional.empty(); // At or above the horizon
    }
    Translation2d offset = direction.toTranslation2d().times(drop / direction.getZ());
    if (offset.getNorm() > maxDistance) {
      return Optional.empty();
    }
    return Optional.of(camera.getTranslation().toTranslation2d().plus(offset));
  }

  private static boolean isOnField(Translation2d position) {
    return position.getX() >= -FIELD_MARGIN
        && position.getX() <= FieldConstants.fieldLength + FIELD_MARGIN
        && position.getY() >= -FIELD_MARGIN
        && position.getY() <= FieldConstants.fieldWidth + FIELD_MARGIN;
  }
}
