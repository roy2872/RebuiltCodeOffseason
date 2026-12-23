package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.subsystems.vision.camera.CameraConfig;
import frc.robot.subsystems.vision.camera.CameraModel;
import frc.robot.subsystems.vision.camera.RobotCamera;
import frc.robot.subsystems.vision.camera.VisionRoiController;
import frc.robot.subsystems.vision.filter.HeadingResetter;
import frc.robot.subsystems.vision.filter.VisionFilter;
import frc.robot.subsystems.vision.objectdetection.ObjectDetectionConfig;
import java.util.Arrays;
import java.util.stream.IntStream;

/**
 * Every camera setting, grouped by what it is for:
 *
 * <ul>
 *   <li>{@link Cameras} - which cameras there are and where they are mounted
 *   <li>{@link Filter} - which AprilTag positions are used, and how far they are trusted
 *   <li>{@link HeadingReset} - when the cameras may reset the robot's angle
 *   <li>{@link Limelight} - Limelight-only settings
 *   <li>{@link Crop} - how the image is cropped around the tags
 *   <li>{@link FuelDetection} - the camera that finds fuel
 * </ul>
 *
 * Numbers that can be tuned while the robot runs are in {@link VisionFilter}.
 */
public final class VisionConstants {
  public static final AprilTagFieldLayout APRIL_TAG_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  /**
   * One constant per camera. Every {@link RobotCamera} here is added to AdvantageScope's
   * config.json by each build, see {@link frc.robot.AdvantageScopeConfig}.
   */
  public static final class Cameras {
    // TODO: measure. Must match the mounting in the Limelight web UI
    public static final CameraConfig TSACHI =
        new CameraConfig(
            "limelight-tsachi",
            CameraModel.LIMELIGHT_3G,
            mounting(-0.266, 0.0, 0.47, 25.0, 180.0),
            Crop.TUNING);

    // PhotonVision cameras, not currently mounted. Pass to VisionIOPhoton / VisionIOPhotonSim to
    // use.
    public static final CameraConfig BACK_LEFT =
        new CameraConfig(
            "BLcamera", CameraModel.OV2311, mounting(-0.285, 0.32, 0.15, 25.0, 120.0), Crop.TUNING);
    public static final CameraConfig BACK_RIGHT =
        new CameraConfig(
            "BRcamera",
            CameraModel.OV2311,
            mounting(-0.285, -0.32, 0.2, 25.0, -120.0),
            Crop.TUNING);

    // Finds fuel, not currently mounted. Always on in simulation; FuelDetection.ON_ROBOT turns it
    // on for real
    // TODO: measure once mounted. Placeholder: above the intake, looking forward and down
    public static final ObjectDetectionConfig FUEL =
        new ObjectDetectionConfig(
            "FuelCamera",
            CameraModel.OV9782,
            mounting(0.25, 0.0, 0.93, -30.0, 0.0),
            0, // pipelineIndex
            0, // classId, the only class of a model trained just on fuel
            0.5, // minConfidence
            5.0); // maxDistanceMeters

    /**
     * Where a camera is on the robot, measured from the robot center on the floor.
     *
     * @param x meters forward
     * @param y meters left
     * @param z meters up
     * @param pitchUpDegrees 0 is level, positive looks up
     * @param yawDegrees 0 looks forward, 90 left, 180 back
     */
    private static Transform3d mounting(
        double x, double y, double z, double pitchUpDegrees, double yawDegrees) {
      // WPILib pitch is positive down
      return new Transform3d(
          x,
          y,
          z,
          new Rotation3d(0.0, Math.toRadians(-pitchUpDegrees), Math.toRadians(yawDegrees)));
    }

    private Cameras() {}
  }

  /** Which positions are used. */
  public static final class Filter {
    /** Highest ambiguity accepted from a single tag. */
    public static final double MAX_AMBIGUITY = 0.4;

    /** Farthest from the floor a position may be, meters. */
    public static final double MAX_Z_ERROR = 0.75;

    /** A single tag closer to the image border than this is ignored: 0 center, 1 edge. */
    public static final double ON_EDGE_THRESHOLD = 0.92;

    /**
     * How much to distrust each camera, in the order RobotContainer creates them. Raise a camera's
     * number to trust it less. Cameras not listed get 1.
     */
    public static final double[] CAMERA_STD_DEV_FACTORS = {1.0, 1.0};

    /**
     * Let every multi-tag solve pull the heading a little. {@link HeadingReset} is the pickier way:
     * it corrects the heading at once, but only when it is clearly wrong (MegaTag1 only while
     * disabled). Off until the camera mounting transform is measured: a wrong mount yaw would turn
     * straight into a heading error. Check it against the logged Roi/LimelightCameraPoseRobotSpace
     * first.
     */
    public static final boolean USE_VISION_HEADING = false;

    private Filter() {}
  }

  /** When the cameras may reset the robot's angle, see {@link HeadingResetter}. */
  public static final class HeadingReset {
    /**
     * Whether the real robot does it by itself. The Auto Heading Reset switch changes it until the
     * next restart; in simulation the switch always starts on.
     *
     * <p>TODO: measure the camera mounting. If the camera's yaw in {@link Cameras} or the Limelight
     * web UI is 5 degrees off, every reset makes the heading 5 degrees off. To check, turn the
     * switch off, line the robot up with the field, reset the gyro, and look at
     * Vision/HeadingReset/ErrorDegrees: it should be about 0.
     */
    public static final boolean AUTOMATIC_ON_ROBOT = true;

    /**
     * A good measurement has at least two tags within this distance, meters. Farther tags in the
     * same frame don't matter.
     */
    public static final double MAX_DISTANCE_PHOTONVISION = 3.0;

    public static final double MAX_DISTANCE_LIMELIGHT = 4.0;
    public static final double MAX_HEIGHT_ERROR = 0.3; // m from the floor
    public static final double MAX_TILT_DEGREES = 10.0;
    public static final double MAX_YAW_RATE_DEG_PER_SEC = 45.0;
    public static final double MAX_SPEED = 1.5; // m/s

    // Enough good measurements: this many in the window, all this close to their average
    public static final double WINDOW_SECONDS = 1.0;
    public static final int MIN_FRAMES = 10;
    public static final double MAX_SPREAD_DEGREES = 2.0;

    // Worth resetting: a smaller error is left alone
    public static final double MIN_ERROR_ENABLED_DEGREES = 2.0;
    public static final double MIN_ERROR_DISABLED_DEGREES = 1.0;
    public static final double COOLDOWN_SECONDS = 5.0;

    private HeadingReset() {}
  }

  public static final class Limelight {
    /**
     * Use MegaTag2 (gyro heading + tags) for translation while enabled, and MegaTag1 only while
     * disabled, when the heading may not be set yet. False uses MegaTag1 all the time.
     */
    public static final boolean USE_MEGATAG_2 = true;

    /** Tags never used for localization (badly mounted, often blocked). */
    public static final int[] IGNORED_TAG_IDS = {};

    /** Every field tag except {@link #IGNORED_TAG_IDS}. */
    public static int[] allowedTagIds() {
      return IntStream.rangeClosed(1, APRIL_TAG_LAYOUT.getTags().size())
          .filter(id -> Arrays.stream(IGNORED_TAG_IDS).noneMatch(ignored -> ignored == id))
          .toArray();
    }

    private Limelight() {}
  }

  public static final class Crop {
    // Robot-specific: acceleration limits should match what the drivetrain can do; anything beyond
    // that (getting hit) is caught by the disturbance logic.
    public static final VisionRoiController.Tuning TUNING =
        new VisionRoiController.Tuning(
            0.1651, // tagSizeMeters (6.5 in)
            0.5, // tagPadFraction
            0.12, // minCropHalfSize
            0.6, // maxCropAreaFraction
            0.03, // commandLatencySec
            10.0, // maxLinearAccel m/s^2
            20.0, // maxAngularAccel rad/s^2
            0.3, // linearVelocityNoise m/s
            0.1, // angularVelocityNoise rad/s
            Math.toRadians(2.0), // tiltNoiseRad
            0.35, // missGrowthPerFrame
            0.3, // trackTimeoutSec
            1.0, // refreshPeriodSec
            20.0, // minTagPixels
            1.3, // downscaleHysteresis
            1.0, // searchDownscale
            4.0, // maxAdaptiveScale
            0.97, // adaptiveScaleDecay
            4.0, // disturbanceInnovationRatio
            1.5, // wheelSlipOmegaThreshold rad/s
            0.5); // disturbanceHoldSec

    private Crop() {}
  }

  public static final class FuelDetection {
    /** Whether the real robot has {@link Cameras#FUEL}. */
    public static final boolean ON_ROBOT = false;

    /** Always on in simulation, and in replay so that simulation logs replay the same. */
    public static final boolean ENABLED = ON_ROBOT || !RobotBase.isReal();

    /** Fuel is forgotten when no frame has arrived for this long. */
    public static final double STALE_SECONDS = 0.3;

    private FuelDetection() {}
  }

  private VisionConstants() {}
}
