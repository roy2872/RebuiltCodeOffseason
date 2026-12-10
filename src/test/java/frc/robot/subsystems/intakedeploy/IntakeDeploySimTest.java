package frc.robot.subsystems.intakedeploy;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.lib.io.MotorIO.Setpoint;
import frc.robot.Constants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Drives the real IntakeDeploy subsystem against its physics sim. */
class IntakeDeploySimTest {
  private static final double TOLERANCE_ROTATIONS = 0.2;
  private static final double MAX_TRAVEL_SECONDS = 1.0;
  private static IntakeDeploy intake;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    // Constants must load before any subsystem, see HoodSimTest
    assertEquals(Constants.Mode.SIM, Constants.currentMode);
    intake = IntakeDeploy.mInstance;
    run(0.2);
  }

  @Test
  void opensAndClosesQuickly() {
    goTo(IntakeDeploy.DEPLOYED, IntakeDeployConstants.INTAKE_DEPLOYED_ANGLE);
    goTo(IntakeDeploy.STOWED, IntakeDeployConstants.INTAKE_STOWED_ANGLE);
  }

  @Test
  void homesOnStowStopAndStopsPushing() {
    goTo(IntakeDeploy.DEPLOYED, IntakeDeployConstants.INTAKE_DEPLOYED_ANGLE);
    goTo(IntakeDeploy.STOWED, IntakeDeployConstants.INTAKE_STOWED_ANGLE);
    assertFalse(intake.isHoming(), "still pushing into the stow stop");
    assertFalse(intake.homingFailed());
    assertTrue(intake.isHomed());
  }

  @Test
  void stopsPushingWhenStalledAtForwardStop() {
    // Past the sim's forward stop (19.5), like an encoder that drifted: the PID would push forever
    intake.applySetpoint(Setpoint.withMotionMagicSetpoint(Rotations.of(25.0)));
    run(1.5);
    // Stall protection retargets to where it stopped, so the motor no longer pushes
    assertEquals(
        IntakeDeployConstants.INTAKE_DEPLOYED_ANGLE.in(Rotations),
        intake.getSetpointDoubleInUnits(),
        TOLERANCE_ROTATIONS);
    assertTrue(
        intake.getStatorCurrent().in(Amps) < 5.0, "still drawing " + intake.getStatorCurrent());
    goTo(IntakeDeploy.STOWED, IntakeDeployConstants.INTAKE_STOWED_ANGLE);
  }

  private static void goTo(Setpoint<Angle> setpoint, Angle expected) {
    intake.applySetpoint(setpoint);
    run(MAX_TRAVEL_SECONDS);
    assertEquals(expected.in(Rotations), intake.getPosition().in(Rotations), TOLERANCE_ROTATIONS);
  }

  private static void run(double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      SimHooks.stepTiming(0.02);
      intake.periodic();
    }
  }
}
