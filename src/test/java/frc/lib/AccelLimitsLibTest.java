package frc.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import frc.robot.Constants;
import frc.robot.subsystems.drive.DriveConstants;
import org.junit.jupiter.api.Test;

class AccelLimitsLibTest {
  private static final double DT = Constants.CYCLE_TIME.in(Units.Seconds);
  private static final double MAX_SPEED = DriveConstants.MAX_SPEED.in(Units.MetersPerSecond);

  private static double acceleration(ChassisSpeeds from, ChassisSpeeds to) {
    return Math.hypot(
            to.vxMetersPerSecond - from.vxMetersPerSecond,
            to.vyMetersPerSecond - from.vyMetersPerSecond)
        / DT;
  }

  @Test
  void smallChangesPassThrough() {
    ChassisSpeeds wanted = new ChassisSpeeds(1.01, 0.02, 0.1);
    ChassisSpeeds limited = accelLimitsLib.applyAccLimits(wanted, new ChassisSpeeds(1.0, 0, 0));
    assertEquals(wanted.vxMetersPerSecond, limited.vxMetersPerSecond, 1e-9);
    assertEquals(wanted.vyMetersPerSecond, limited.vyMetersPerSecond, 1e-9);
    assertEquals(wanted.omegaRadiansPerSecond, limited.omegaRadiansPerSecond, 1e-9);
  }

  @Test
  void neverAcceleratesHardEnoughToSkid() {
    double[] speeds = {-4, -1, 0, 1, 4};
    for (double wantedX : speeds) {
      for (double wantedY : speeds) {
        for (double currentX : speeds) {
          ChassisSpeeds current = new ChassisSpeeds(currentX, 0.5, 0);
          ChassisSpeeds limited =
              accelLimitsLib.applyAccLimits(new ChassisSpeeds(wantedX, wantedY, 0), current);
          assertTrue(acceleration(current, limited) <= DriveConstants.MAX_SKID_ACCEL + 1e-6);
        }
      }
    }
  }

  @Test
  void cannotAccelerateForwardAtTopSpeedButCanBrake() {
    ChassisSpeeds current = new ChassisSpeeds(MAX_SPEED, 0, 0);
    ChassisSpeeds faster =
        accelLimitsLib.applyAccLimits(new ChassisSpeeds(MAX_SPEED + 2, 0, 0), current);
    assertEquals(MAX_SPEED, faster.vxMetersPerSecond, 1e-9);

    ChassisSpeeds braking = accelLimitsLib.applyAccLimits(new ChassisSpeeds(), current);
    assertEquals(MAX_SPEED - DriveConstants.MAX_SKID_ACCEL * DT, braking.vxMetersPerSecond, 1e-9);
  }

  @Test
  void limitsRotationInBothDirections() {
    double maxStep = DriveConstants.MAX_ROTATIONAL_ACCEL * DT;
    ChassisSpeeds stopped = new ChassisSpeeds();
    assertEquals(
        maxStep,
        accelLimitsLib.applyAccLimits(new ChassisSpeeds(0, 0, 5), stopped).omegaRadiansPerSecond,
        1e-9);
    assertEquals(
        -maxStep,
        accelLimitsLib.applyAccLimits(new ChassisSpeeds(0, 0, -5), stopped).omegaRadiansPerSecond,
        1e-9);
  }

  @Test
  void reachesTheWantedSpeedAndStaysThere() {
    ChassisSpeeds wanted = new ChassisSpeeds(2.0, -1.0, 1.5);
    ChassisSpeeds speeds = new ChassisSpeeds(-2.0, 1.0, 0);
    for (int i = 0; i < 100; i++) { // 2 seconds
      speeds = accelLimitsLib.applyAccLimits(wanted, speeds);
    }
    assertEquals(wanted.vxMetersPerSecond, speeds.vxMetersPerSecond, 1e-6);
    assertEquals(wanted.vyMetersPerSecond, speeds.vyMetersPerSecond, 1e-6);
    assertEquals(wanted.omegaRadiansPerSecond, speeds.omegaRadiansPerSecond, 1e-6);
  }
}
