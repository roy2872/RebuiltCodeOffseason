package frc.robot.subsystems.vision.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.camera.CameraConfig;
import frc.robot.subsystems.vision.camera.VisionRoiController.RobotMotion;
import frc.robot.subsystems.vision.io.VisionIO.VisionIOInputs;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.proto.Photon.ProtobufDeviceMetrics;

/** The FPS, latency and CPU numbers logged for each camera. */
class CameraPerformanceTest {
  @BeforeAll
  static void initialize() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  @Test
  void limelightReportsItsOwnNumbers() {
    CameraConfig config = VisionConstants.Cameras.TSACHI;
    var table = NetworkTableInstance.getDefault().getTable(config.name());
    VisionIO io =
        new VisionIOLimelight(
            config,
            VisionIOLimelight.Options.DEFAULT,
            () -> Rotation2d.kZero,
            () -> new RobotMotion(0, 0, 0, 0));
    // [CPU temperature, CPU use, RAM use, FPS]
    table.getEntry("hw").setDoubleArray(new double[] {61.0, 45.0, 30.0, 52.0});
    table.getEntry("tl").setDouble(12.0);
    table.getEntry("cl").setDouble(8.0);
    table.getEntry("hb").setDouble(1.0);

    VisionIOInputs inputs = new VisionIOInputs();
    io.updateInputs(inputs);
    assertTrue(inputs.connected);
    assertEquals(52.0, inputs.fps);
    assertEquals(20.0, inputs.latencyMs);
    assertEquals(45.0, inputs.cpuUsagePercent);
    assertEquals(61.0, inputs.cpuTempCelsius);

    // The heartbeat stopped: the old numbers must not look current
    SimHooks.stepTiming(1.0);
    io.updateInputs(inputs);
    assertEquals(0.0, inputs.fps);
    assertTrue(Double.isNaN(inputs.latencyMs));
    assertTrue(Double.isNaN(inputs.cpuUsagePercent));
    assertTrue(Double.isNaN(inputs.cpuTempCelsius));
  }

  @Test
  void photonCameraMeasuresFpsAndLatency() {
    VisionIO io =
        new VisionIOPhotonSim(
            VisionConstants.Cameras.BACK_LEFT,
            VisionIOPhoton.Options.DEFAULT,
            // 40 FPS, 10 ms. Latency over 25 ms would lower the simulated FPS
            new VisionIOPhotonSim.SimOptions(40.0, 10.0, 0.0, 0.0, 0.0, false),
            () -> Pose2d.kZero,
            () -> Rotation2d.kZero);
    VisionIOInputs inputs = new VisionIOInputs();
    for (int i = 0; i < 100; i++) {
      SimHooks.stepTiming(0.02);
      io.updateInputs(inputs);
    }
    assertEquals(40.0, inputs.fps, 1.0);
    assertEquals(10.0, inputs.latencyMs, 0.1);
    // Simulated cameras have no coprocessor
    assertTrue(Double.isNaN(inputs.cpuUsagePercent));
  }

  @Test
  void photonCpuComesFromTheCamerasOwnCoprocessor() {
    publishCoprocessor("aa:aa", "left-pi", "LeftCamera", 35.0);
    publishCoprocessor("bb:bb", "right-pi", "RightCamera", 80.0);

    var metrics = new PhotonCoprocessorMetrics("RightCamera").get(0.0);
    assertEquals(80.0, metrics.orElseThrow().getCpuUtil());
    assertTrue(new PhotonCoprocessorMetrics("NoSuchCamera").get(0.0).isEmpty());
  }

  private static void publishCoprocessor(String mac, String hostname, String camera, double cpu) {
    var root = NetworkTableInstance.getDefault().getTable("/photonvision");
    var table = root.getSubTable("coprocessors").getSubTable(mac);
    table.getEntry("hostname").setString(hostname);
    table.getEntry("cameraNames").setStringArray(new String[] {camera});
    root.getSubTable("/metrics")
        .getProtobufTopic(hostname, new PhotonCoprocessorMetrics.MetricsProto())
        .publish()
        .set(ProtobufDeviceMetrics.newInstance().setCpuUtil(cpu));
  }
}
