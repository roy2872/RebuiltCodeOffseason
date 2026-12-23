package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.drive.DriveToPose;
import frc.lib.drive.DriveToPose.EndReason;
import frc.lib.drive.DriveToPose.Phase;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import org.ironmaple.simulation.SimulatedArena;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Stops accurately at a far and a near target in the physics sim. */
class DriveToPoseSimTest {
  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
  }

  @Test
  void farTarget() throws InterruptedException {
    Run run =
        drive(
            new Pose2d(3.0, 6.5, Rotation2d.kZero), new Pose2d(1.8, 1.5, Rotation2d.k180deg), 8.0);
    assertTrue(run.pathfound, "didn't pathfind");
    assertTrue(run.speedBeforeHandover > 0.8, "crawled in at " + run.speedBeforeHandover);
    assertTrue(
        run.slowestJustAfterHandover > 0.6 * run.speedBeforeHandover,
        "braked at the handover: "
            + run.speedBeforeHandover
            + " to "
            + run.slowestJustAfterHandover);
  }

  @Test
  void nearTargetWithATurn() throws InterruptedException {
    Run run =
        drive(
            new Pose2d(2.5, 3.0, Rotation2d.kZero),
            new Pose2d(2.2, 3.25, Rotation2d.kCCW_90deg),
            2.5);
    assertFalse(run.pathfound, "pathfound for a target inside the switch distance");
  }

  private static class Run {
    boolean pathfound = false;
    double speedBeforeHandover = 0.0;
    double slowestJustAfterHandover = Double.POSITIVE_INFINITY;
    double overshoot = 0.0;
  }

  private static Run drive(Pose2d start, Pose2d target, double maxSeconds)
      throws InterruptedException {
    Drive.mInstance.driveSimulation.setSimulationWorldPose(start);
    RobotState.mInstance.resetPose(start);
    step();

    DriveToPose command = RebuiltDriveAdapter.driveToInZone(target);
    CommandScheduler.getInstance().schedule(command);
    Run run = new Run();
    int loopsSinceHandover = 0;
    int loops = 0;
    Pose2d approachFrom = null;
    double pathSpeed = 0.0;
    for (; loops < maxSeconds / 0.02 && command.isScheduled(); loops++) {
      step();
      ChassisSpeeds speeds =
          Drive.mInstance.driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();
      double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
      Pose2d pose = RobotState.mInstance.getEstimatedPose();
      if (command.phase() == Phase.FINAL_APPROACH) {
        if (approachFrom == null) approachFrom = pose;
        Translation2d line = target.getTranslation().minus(approachFrom.getTranslation());
        double past =
            pose.getTranslation().minus(target.getTranslation()).dot(line) / line.getNorm();
        run.overshoot = Math.max(run.overshoot, past);
      }
      if (command.phase() == Phase.PATHFINDING) {
        run.pathfound = true;
        pathSpeed = speed;
      } else if (run.pathfound && loopsSinceHandover < 5) { // the first 0.1 s
        loopsSinceHandover++;
        run.speedBeforeHandover = pathSpeed;
        run.slowestJustAfterHandover = Math.min(run.slowestJustAfterHandover, speed);
      }
    }
    assertFalse(command.isScheduled(), "didn't arrive in " + maxSeconds + " s");
    assertEquals(EndReason.ON_TARGET, command.endReason());

    for (int i = 0; i < 25; i++) step(); // let it come to rest
    Pose2d estimate = RobotState.mInstance.getEstimatedPose();
    double error = estimate.getTranslation().getDistance(target.getTranslation());
    double headingError = Math.abs(estimate.getRotation().minus(target.getRotation()).getDegrees());
    // Where it really is. No cameras here, so over a long drive the wheel odometry drifts from this
    Pose2d real = Drive.mInstance.driveSimulation.getSimulatedDriveTrainPose();
    double realError = real.getTranslation().getDistance(target.getTranslation());
    System.out.printf(
        "%.2f s, %.4f m and %.2f deg off (really %.4f m), handover %.2f to %.2f m/s, %.3f m past%n",
        loops * 0.02,
        error,
        headingError,
        realError,
        run.speedBeforeHandover,
        run.slowestJustAfterHandover,
        run.overshoot);
    assertTrue(error < DriveConstants.DRIVE_TO_POSE.toleranceMeters(), error + " m off");
    assertTrue(
        headingError < DriveConstants.DRIVE_TO_POSE.toleranceDegrees(), headingError + " deg off");
    assertTrue(realError < 0.1, "really " + realError + " m off");
    assertTrue(run.overshoot < 0.1, "drove " + run.overshoot + " m past the target");
    return run;
  }

  private static void step() throws InterruptedException {
    SimHooks.stepTiming(0.02);
    CommandScheduler.getInstance().run();
    SimulatedArena.getInstance().simulationPeriodic();
    Thread.sleep(2); // the pathfinder plans on its own thread
  }
}
