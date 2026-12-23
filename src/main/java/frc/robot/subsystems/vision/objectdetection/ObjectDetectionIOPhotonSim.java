package frc.robot.subsystems.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.lib.sim.FuelSim;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.io.VisionIOPhotonSim;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.function.Supplier;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Simulates the camera looking at the fuel in {@link FuelSim}, then runs the result through the
 * real {@link ObjectDetectionIOPhoton} code.
 *
 * <p>Fuel is hidden by closer fuel and by the hubs. Other field parts and the robot itself don't
 * hide anything, and there are no false detections.
 */
public class ObjectDetectionIOPhotonSim extends ObjectDetectionIOPhoton {

  /**
   * Limits of the simulated detector.
   *
   * @param camera frame rate, latency and noise. The noise moves the edges of the detected box
   * @param maxDetections most objects reported in one frame, closest first. PhotonLib allows 50
   * @param maxRangeMeters fuel farther than this is too small to detect
   */
  public record SimOptions(
      VisionIOPhotonSim.SimOptions camera, int maxDetections, double maxRangeMeters) {
    // Slower and less exact than AprilTags
    public static final SimOptions DEFAULT =
        new SimOptions(new VisionIOPhotonSim.SimOptions(30.0, 40.0, 5.0, 1.0, 0.5, false), 20, 6.0);
  }

  private static final String TARGET_TYPE = "fuel";
  private static final TargetModel FUEL_MODEL = new TargetModel(2 * FuelSim.FUEL_RADIUS);

  // Not shared with the AprilTag cameras, or they would see the fuel
  private final VisionSystemSim visionSim;
  private final PhotonCameraSim cameraSim;
  private final ObjectDetectionConfig config;
  private final SimOptions simOptions;
  private final Supplier<Pose2d> simPoseSupplier;
  private final Supplier<Translation3d[]> fuelSupplier;

  /**
   * @param simPoseSupplier ground truth robot pose from the physics sim
   * @param fuelSupplier center of every fuel on the field
   */
  public ObjectDetectionIOPhotonSim(
      ObjectDetectionConfig config,
      SimOptions simOptions,
      Supplier<Pose2d> simPoseSupplier,
      Supplier<Translation3d[]> fuelSupplier) {
    super(config);
    this.config = config;
    this.simOptions = simOptions;
    this.simPoseSupplier = simPoseSupplier;
    this.fuelSupplier = fuelSupplier;

    cameraSim =
        new PhotonCameraSim(
            camera,
            VisionIOPhotonSim.simProperties(config.model(), simOptions.camera()),
            VisionConstants.APRIL_TAG_LAYOUT);
    cameraSim.enableRawStream(simOptions.camera().enableStreams());
    cameraSim.enableProcessedStream(simOptions.camera().enableStreams());
    visionSim = new VisionSystemSim(config.name());
    visionSim.addCamera(cameraSim, config.robotToCamera());
  }

  @Override
  public void updateInputs(ObjectDetectionIOInputs inputs) {
    Pose2d robot = simPoseSupplier.get();
    visionSim.removeVisionTargets(TARGET_TYPE);
    visionSim.addVisionTargets(
        TARGET_TYPE,
        visibleFuel(new Pose3d(robot).transformBy(config.robotToCamera()))
            .toArray(VisionTargetSim[]::new));
    visionSim.update(robot);
    super.updateInputs(inputs);
  }

  /**
   * PhotonLib's simulation measures pitch as if the target were straight ahead, unlike the real
   * PhotonVision. Without this, fuel at the side of the image looks up to 0.25 m too far away.
   */
  @Override
  protected Rotation2d pitchOf(PhotonTrackedTarget target) {
    double yaw = Math.toRadians(target.getYaw());
    return new Rotation2d(Math.atan(Math.tan(Math.toRadians(target.getPitch())) * Math.cos(yaw)));
  }

  /**
   * The closest fuel the camera can see. PhotonLib doesn't check what is behind what, and with too
   * many targets it keeps the farthest ones, so both are handled here.
   */
  private List<VisionTargetSim> visibleFuel(Pose3d cameraPose) {
    Translation3d cameraPosition = cameraPose.getTranslation();
    List<VisionTargetSim> inView =
        Arrays.stream(fuelSupplier.get())
            .filter(fuel -> fuel.getDistance(cameraPosition) <= simOptions.maxRangeMeters())
            .sorted(Comparator.comparingDouble(fuel -> fuel.getDistance(cameraPosition)))
            .map(fuel -> new VisionTargetSim(new Pose3d(fuel, Rotation3d.kZero), FUEL_MODEL))
            .filter(target -> cameraSim.canSeeTargetPose(cameraPose, target))
            .toList();

    List<VisionTargetSim> visible = new ArrayList<>();
    List<Translation3d> closerFuel = new ArrayList<>(); // Relative to the camera
    for (VisionTargetSim target : inView) {
      if (visible.size() >= simOptions.maxDetections()) break;
      Translation3d position = target.getPose().getTranslation();
      Translation3d fromCamera = position.minus(cameraPosition);
      if (closerFuel.stream().noneMatch(closer -> hides(closer, fromCamera))
          && !FuelSim.Hub.BLUE_HUB.blocksView(cameraPosition, position)
          && !FuelSim.Hub.RED_HUB.blocksView(cameraPosition, position)) {
        visible.add(target);
      }
      closerFuel.add(fromCamera);
    }
    return visible;
  }

  /** Whether the line to the far fuel's center goes through the closer one. */
  private static boolean hides(Translation3d closer, Translation3d far) {
    double along = closer.dot(far) / far.getNorm();
    double distanceSquared = closer.getSquaredNorm() - along * along;
    return along > 0 && distanceSquared < FuelSim.FUEL_RADIUS * FuelSim.FUEL_RADIUS;
  }
}
