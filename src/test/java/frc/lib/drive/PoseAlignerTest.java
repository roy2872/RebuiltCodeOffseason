package frc.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

/** The approach math on an ideal robot that does exactly what it is told. */
class PoseAlignerTest {
  static final DriveToPoseConfig CONFIG =
      new DriveToPoseConfig(0.5, 5, 5, 3, 4, 540, 720, 0.03, 2, 0.1, 15, 0, 1);
  private static final double DT = 0.02;
  private static final Pose2d TARGET = new Pose2d(2, 3, Rotation2d.k180deg);

  @Test
  void firstSpeedsContinueTheRobotsMotion() {
    ChassisSpeeds moving = new ChassisSpeeds(1.0, -1.2, 1.5); // towards the target and sideways
    Pose2d pose = new Pose2d(1.5, 3, Rotation2d.fromDegrees(150));
    ChassisSpeeds first = new PoseAligner(CONFIG, TARGET, pose, moving, DT).calculate(pose);
    assertSmooth(moving, first);
  }

  @Test
  void aStartFasterThanTheLimitIsNotCutDownInOneStep() {
    ChassisSpeeds moving = new ChassisSpeeds(4.5, 0, 0);
    Pose2d pose = new Pose2d(-2, 3, Rotation2d.k180deg);
    ChassisSpeeds first = new PoseAligner(CONFIG, TARGET, pose, moving, DT).calculate(pose);
    assertSmooth(moving, first);
  }

  @Test
  void reachesTheTargetSmoothlyFromAnyMotion() {
    for (double vx : new double[] {-1.0, 0.0, 1.7}) {
      for (double vy : new double[] {-1.0, 0.0, 1.0}) {
        for (double degrees : new double[] {-170, 0, 170}) {
          arrivesSmoothly(
              new Pose2d(1.6, 3.2, Rotation2d.fromDegrees(degrees)), new ChassisSpeeds(vx, vy, 0));
        }
      }
    }
  }

  @Test
  void lagCompensationBrakesEarlier() {
    Pose2d pose = new Pose2d(1.7, 3, Rotation2d.k180deg);
    ChassisSpeeds moving = new ChassisSpeeds(1.5, 0, 0); // needs all of the 0.3 m to brake
    var lagging = new DriveToPoseConfig(0.5, 5, 5, 3, 4, 540, 720, 0.03, 2, 0.1, 15, 0.1, 1);
    double without =
        new PoseAligner(CONFIG, TARGET, pose, moving, DT).calculate(pose).vxMetersPerSecond;
    double with =
        new PoseAligner(lagging, TARGET, pose, moving, DT).calculate(pose).vxMetersPerSecond;
    assertEquals(4 * 0.1, without - with, 0.05);
  }

  @Test
  void startingOnTheTargetIsFine() {
    PoseAligner aligner = new PoseAligner(CONFIG, TARGET, TARGET, new ChassisSpeeds(), DT);
    ChassisSpeeds speeds = aligner.calculate(TARGET);
    assertEquals(0.0, Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), 1e-6);
    assertEquals(0.0, speeds.omegaRadiansPerSecond, 1e-6);
    assertEquals(0.0, aligner.plannedSeconds(), 1e-6);
    assertTrue(aligner.isAtTarget(TARGET, new ChassisSpeeds()));
  }

  @Test
  void notThereWhileMovingOrOffInPositionOrHeading() {
    PoseAligner aligner = new PoseAligner(CONFIG, TARGET, TARGET, new ChassisSpeeds(), DT);
    ChassisSpeeds still = new ChassisSpeeds();
    assertFalse(aligner.isAtTarget(TARGET, new ChassisSpeeds(0.5, 0, 0)));
    assertFalse(aligner.isAtTarget(TARGET, new ChassisSpeeds(0, 0, 1)));
    assertFalse(aligner.isAtTarget(new Pose2d(2.04, 3, Rotation2d.k180deg), still));
    assertFalse(aligner.isAtTarget(new Pose2d(2, 3, Rotation2d.fromDegrees(177)), still));
    // The heading wraps around: -179 is 1 degree from 180
    assertTrue(aligner.isAtTarget(new Pose2d(2, 3, Rotation2d.fromDegrees(-179)), still));
  }

  private static void arrivesSmoothly(Pose2d start, ChassisSpeeds startSpeeds) {
    PoseAligner aligner = new PoseAligner(CONFIG, TARGET, start, startSpeeds, DT);
    Pose2d pose = start;
    ChassisSpeeds last = startSpeeds;
    double planned = aligner.plannedSeconds();
    double time = 0.0;
    while (!aligner.isAtTarget(pose, last)) {
      ChassisSpeeds speeds = aligner.calculate(pose);
      assertSmooth(last, speeds);
      pose =
          new Pose2d(
              pose.getX() + speeds.vxMetersPerSecond * DT,
              pose.getY() + speeds.vyMetersPerSecond * DT,
              pose.getRotation().plus(new Rotation2d(speeds.omegaRadiansPerSecond * DT)));
      last = speeds;
      time += DT;
      assertTrue(time < planned + 0.5, "too slow from " + start + startSpeeds);
    }
  }

  /** No more change in one loop than the acceleration limits, plus some for feedback. */
  private static void assertSmooth(ChassisSpeeds from, ChassisSpeeds to) {
    double change =
        Math.hypot(
            to.vxMetersPerSecond - from.vxMetersPerSecond,
            to.vyMetersPerSecond - from.vyMetersPerSecond);
    assertTrue(change < 4 * DT * Math.sqrt(2) * 1.5, from + " jumped to " + to);
    double turnChange = Math.abs(to.omegaRadiansPerSecond - from.omegaRadiansPerSecond);
    assertTrue(turnChange < Math.toRadians(720) * DT * 1.5, from + " jumped to " + to);
  }
}
