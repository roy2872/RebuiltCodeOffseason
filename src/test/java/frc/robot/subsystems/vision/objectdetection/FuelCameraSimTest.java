package frc.robot.subsystems.vision.objectdetection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.VisionConstants;
import org.junit.jupiter.api.Test;

/** The fuel camera is on in simulation, and sees the fuel on the field. */
class FuelCameraSimTest {
  @Test
  void seesTheNeutralZoneFuel() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
    RobotContainer container = new RobotContainer();
    // Facing the fuel in the middle of the field
    Pose2d robot = new Pose2d(6.0, 2.5, Rotation2d.kZero);
    Drive.mInstance.driveSimulation.setSimulationWorldPose(robot);
    RobotState.mInstance.resetPose(robot);
    for (int i = 0; i < 50; i++) {
      step(container);
    }

    ObjectDetection camera = container.getObjectDetection().orElseThrow();
    assertTrue(camera.isConnected());
    assertFalse(camera.getFuel().isEmpty());
    // The front row of the starting fuel is at x = 7.42
    double closest = camera.getClosestFuel(robot.getTranslation()).orElseThrow().position().getX();
    assertEquals(7.42, closest, 0.2);

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    // The lines stay on the camera and the fuel while driving sideways and turning
    CommandScheduler.getInstance()
        .schedule(
            Drive.mInstance.run(
                () -> Drive.mInstance.runVelocity(new ChassisSpeeds(0.0, 1.0, 0.4))));
    double cameraError = 0.0;
    double fuelError = 0.0;
    for (int i = 0; i < 60; i++) {
      step(container);
      var path = camera.getCameraToFuel();
      assertFalse(path.isEmpty());
      Pose3d realCamera =
          new Pose3d(Drive.mInstance.driveSimulation.getSimulatedDriveTrainPose())
              .transformBy(VisionConstants.Cameras.FUEL.robotToCamera());
      cameraError =
          Math.max(
              cameraError, path.get(0).getTranslation().getDistance(realCamera.getTranslation()));
      double frontRow =
          path.stream()
              .skip(1)
              .filter(p -> p.getZ() < 0.1)
              .mapToDouble(Pose3d::getX)
              .min()
              .orElseThrow();
      fuelError = Math.max(fuelError, Math.abs(frontRow - 7.42));
    }
    Pose2d end = Drive.mInstance.driveSimulation.getSimulatedDriveTrainPose();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    assertTrue(end.getY() > robot.getY() + 0.5 && end.getRotation().getDegrees() > 10);
    assertEquals(0.0, cameraError, 0.1);
    assertEquals(0.0, fuelError, 0.15);
  }

  private static void step(RobotContainer container) {
    SimHooks.stepTiming(0.02);
    container.updateSimulationInputs();
    CommandScheduler.getInstance().run();
    container.periodic();
    container.updateSimulation();
  }
}
