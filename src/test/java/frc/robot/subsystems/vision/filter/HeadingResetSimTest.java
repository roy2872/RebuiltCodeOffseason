package frc.robot.subsystems.vision.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants;
import frc.robot.DashboardOverrides;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The whole robot in simulation, believing it is turned differently than it really is. */
class HeadingResetSimTest {
  // The camera looks backward, at the blue hub's tags about 1.5 m away
  private static final Pose2d NEAR_HUB = new Pose2d(2.2, 4.035, Rotation2d.k180deg);
  private static final double WRONG_BY_DEGREES = 12.0;

  private static RobotContainer container;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
    container = new RobotContainer();
  }

  @BeforeEach
  void believeAWrongHeading() {
    DashboardOverrides.AUTO_HEADING_RESET.setNow(false);
    Drive.mInstance.driveSimulation.setSimulationWorldPose(NEAR_HUB);
    run(1.0); // Lets the gyro see the move
    RobotState.mInstance.resetPose(
        new Pose2d(
            NEAR_HUB.getTranslation(),
            NEAR_HUB.getRotation().plus(Rotation2d.fromDegrees(WRONG_BY_DEGREES))));
  }

  @Test
  void correctsAWrongHeading() {
    DashboardOverrides.AUTO_HEADING_RESET.setNow(true);
    run(2.0);
    assertEquals(0.0, headingErrorDegrees(), 1.5);
    assertTrue(
        RobotState.mInstance
                .getEstimatedPose()
                .getTranslation()
                .getDistance(NEAR_HUB.getTranslation())
            < 0.2);
  }

  @Test
  void onlyTheButtonWorksWhileAutomaticIsOff() {
    run(2.0);
    assertEquals(WRONG_BY_DEGREES, headingErrorDegrees(), 1.0);

    DashboardOverrides.RESET_HEADING_FROM_VISION.setNow(true);
    run(0.2);
    assertEquals(0.0, headingErrorDegrees(), 1.5);
  }

  private static double headingErrorDegrees() {
    return RobotState.mInstance.getRotation().minus(NEAR_HUB.getRotation()).getDegrees();
  }

  private static void run(double seconds) {
    for (int i = 0; i < seconds / 0.02; i++) {
      SimHooks.stepTiming(0.02);
      container.updateSimulationInputs();
      CommandScheduler.getInstance().run();
      container.periodic();
      container.updateSimulation();
    }
  }
}
