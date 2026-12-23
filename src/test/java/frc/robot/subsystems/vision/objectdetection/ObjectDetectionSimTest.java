package frc.robot.subsystems.vision.objectdetection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.lib.sim.FuelSim;
import frc.robot.subsystems.vision.camera.CameraModel;
import frc.robot.subsystems.vision.objectdetection.ObjectDetectionIO.Detection;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Fuel seen by the simulated camera must be placed where it really is. */
class ObjectDetectionSimTest {
  // Off-center and turned, so a wrong sign or a skipped transform shows up
  private static final ObjectDetectionConfig CONFIG =
      new ObjectDetectionConfig(
          "test-fuel-camera",
          CameraModel.OV9782,
          new Transform3d(
              0.2, 0.15, 0.5, new Rotation3d(0.0, Math.toRadians(20.0), Math.toRadians(10.0))),
          0,
          0,
          0.5,
          5.0);
  // In the neutral zone, with no hub in view
  private static final Pose2d START = new Pose2d(7.0, 2.0, Rotation2d.fromDegrees(35.0));

  private static Pose2d robot;
  private static Translation3d[] fuelOnField;
  private static ObjectDetection detection;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    robot = START;
    fuelOnField = new Translation3d[0];
    detection =
        new ObjectDetection(
            CONFIG,
            new ObjectDetectionIOPhotonSim(
                CONFIG,
                ObjectDetectionIOPhotonSim.SimOptions.DEFAULT,
                () -> robot,
                () -> fuelOnField),
            timestamp -> Optional.of(robot));
  }

  @BeforeEach
  void reset() {
    robot = START;
    fuelOnField = new Translation3d[0];
    run();
  }

  @Test
  void findsFuelWhereItIs() {
    fuelOnField = fuelAt(ahead(1.5, 0.3), ahead(2.5, -0.4), ahead(3.5, 1.0));
    run();

    assertTrue(detection.isConnected());
    assertEquals(3, detection.getFuel().size());
    for (Translation3d real : fuelOnField) {
      Translation2d position = real.toTranslation2d();
      double error =
          detection.getClosestFuel(position).orElseThrow().position().getDistance(position);
      assertTrue(error < 0.1, "fuel at " + position + " was off by " + error + " m");
    }
  }

  @Test
  void drawsALineFromTheCameraToEachFuel() {
    fuelOnField = fuelAt(ahead(1.5, 0.3), ahead(2.5, -0.4));
    run();

    Pose3d camera = new Pose3d(robot).transformBy(CONFIG.robotToCamera());
    var lines = detection.getCameraToFuel();
    assertEquals(5, lines.size()); // camera, fuel, camera, fuel, camera
    for (int i = 0; i < 2; i++) {
      assertEquals(
          0.0, lines.get(2 * i).getTranslation().getDistance(camera.getTranslation()), 1e-6);
      Translation3d end = lines.get(2 * i + 1).getTranslation();
      Translation2d fuel = detection.getFuel().get(i).position();
      assertEquals(0.0, end.toTranslation2d().getDistance(fuel), 1e-6);
    }
  }

  @Test
  void forgetsFuelThatIsGone() {
    fuelOnField = fuelAt(ahead(2.0, 0.0));
    run();
    assertEquals(1, detection.getFuel().size());

    fuelOnField = new Translation3d[0];
    run();
    assertTrue(detection.getFuel().isEmpty());
    assertTrue(detection.getCameraToFuel().isEmpty());
  }

  @Test
  void doesNotSeeFuelBehindTheRobot() {
    fuelOnField = fuelAt(ahead(-2.0, 0.0));
    run();
    assertTrue(detection.getFuel().isEmpty());
  }

  @Test
  void doesNotSeeFuelBehindTheHub() {
    // Looking along +x at the blue hub, with the fuel 1 m past its center
    Translation2d hub = FuelSim.Hub.BLUE_HUB.getCenter();
    robot = new Pose2d(hub.getX() - 1.8, hub.getY(), Rotation2d.kZero);
    fuelOnField = fuelAt(hub.plus(new Translation2d(1.0, 0.0)));
    run();
    assertTrue(detection.getFuel().isEmpty());
  }

  /** With the starting fuel there are far more than PhotonLib reports, and it drops the closest. */
  @Test
  void keepsTheClosestFuelOnAFullField() {
    FuelSim sim = new FuelSim("Test/Fuel");
    sim.spawnStartingFuel();
    robot = new Pose2d(5.8, 4.0, Rotation2d.kZero);
    fuelOnField = sim.getFuelPositions();
    run();

    var fuel = detection.getFuel();
    assertFalse(fuel.isEmpty());
    assertTrue(fuel.size() <= ObjectDetectionIOPhotonSim.SimOptions.DEFAULT.maxDetections());
    double closestX =
        Arrays.stream(fuelOnField)
            .mapToDouble(Translation3d::getX)
            .filter(x -> x > robot.getX())
            .min()
            .orElseThrow();
    // The front row of the pile
    assertTrue(
        fuel.stream().anyMatch(f -> Math.abs(f.position().getX() - closestX) < 0.15),
        fuel.toString());
  }

  /** A different class, or one the model is unsure about, is ignored. */
  @Test
  void filtersClassAndConfidence() {
    Rotation2d zero = Rotation2d.kZero;
    ObjectDetectionIO io =
        new ObjectDetectionIO() {
          @Override
          public void updateInputs(ObjectDetectionIOInputs inputs) {
            inputs.connected = true;
            inputs.frameTimestamp = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
            inputs.detections =
                new Detection[] {
                  new Detection(zero, zero, 1.0, 0, 0.9),
                  new Detection(zero, zero, 1.0, 1, 0.9), // Wrong class
                  new Detection(zero, zero, 1.0, 0, 0.2), // Unsure
                  new Detection(zero, Rotation2d.fromDegrees(25.0), 1.0, 0, 0.9) // Above horizon
                };
          }
        };
    var filtered = new ObjectDetection(CONFIG, io, timestamp -> Optional.of(START));
    filtered.periodic();
    assertEquals(List.of(0.9), filtered.getFuel().stream().map(f -> f.confidence()).toList());
  }

  private static void run() {
    for (int i = 0; i < 25; i++) {
      SimHooks.stepTiming(0.02);
      detection.periodic();
    }
  }

  /** A point relative to the robot: x forward, y left. */
  private static Translation2d ahead(double x, double y) {
    return robot.transformBy(new Transform2d(x, y, Rotation2d.kZero)).getTranslation();
  }

  private static Translation3d[] fuelAt(Translation2d... positions) {
    return Arrays.stream(positions)
        .map(p -> new Translation3d(p.getX(), p.getY(), FuelSim.FUEL_RADIUS))
        .toArray(Translation3d[]::new);
  }
}
