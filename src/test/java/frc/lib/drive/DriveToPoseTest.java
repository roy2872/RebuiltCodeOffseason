package frc.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.drive.DriveToPose.EndReason;
import frc.lib.drive.DriveToPose.Phase;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** The phases, with a fake robot and a fake pathfinder that drives along x at 2 m/s. */
class DriveToPoseTest {
  private static final double DT = 0.02;
  private static final Pose2d TARGET = new Pose2d(5, 0, Rotation2d.kZero);

  private Pose2d pose = Pose2d.kZero;
  private ChassisSpeeds speeds = new ChassisSpeeds();
  private boolean stuck = false;
  private double pathEndsAtX = Double.POSITIVE_INFINITY;
  private int speedCommandsThisLoop = 0;
  private final List<FakePath> paths = new ArrayList<>();

  private class FakePath extends Command {
    Boolean interrupted = null;

    @Override
    public void execute() {
      drive(new ChassisSpeeds(2, 0, 0));
    }

    @Override
    public boolean isFinished() {
      return pose.getX() >= pathEndsAtX;
    }

    @Override
    public void end(boolean interrupted) {
      this.interrupted = interrupted;
    }
  }

  private final DriveToPose command =
      new DriveToPose(
          TARGET,
          new DriveToPose.Hooks(
              new Subsystem() {},
              () -> pose,
              () -> speeds,
              this::drive,
              target -> {
                paths.add(new FakePath());
                return paths.get(paths.size() - 1);
              },
              DT),
          () -> PoseAlignerTest.CONFIG);

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  @Test
  void pathfindsThenApproachesWithoutStopping() {
    command.initialize();
    assertEquals(Phase.PATHFINDING, command.phase());
    boolean sawApproach = false;
    double speedAtHandover = 0.0;
    for (int i = 0; i < 500 && !loop(); i++) {
      if (!sawApproach && command.phase() == Phase.FINAL_APPROACH) {
        sawApproach = true;
        speedAtHandover = speeds.vxMetersPerSecond;
        assertEquals(0.5, TARGET.getX() - pose.getX(), 0.1);
      }
    }
    command.end(false);
    assertTrue(sawApproach);
    assertEquals(2.0, speedAtHandover, 0.15);
    assertEquals(1, paths.size());
    assertTrue(paths.get(0).interrupted, "a normal end would make PathPlanner stop the robot");
    assertEquals(EndReason.ON_TARGET, command.endReason());
    assertEquals(0.0, speeds.vxMetersPerSecond);
  }

  @Test
  void skipsPathfindingWhenClose() {
    pose = new Pose2d(4.7, 0.2, Rotation2d.kCCW_90deg);
    command.initialize();
    assertEquals(Phase.FINAL_APPROACH, command.phase());
    for (int i = 0; i < 500 && !loop(); i++) {}
    assertTrue(paths.isEmpty());
    assertEquals(EndReason.ON_TARGET, command.endReason());
  }

  @Test
  void stopsWhenInterruptedInEitherPhase() {
    command.initialize();
    loop();
    command.end(true);
    assertTrue(paths.get(0).interrupted);
    assertEquals(0.0, speeds.vxMetersPerSecond);
    assertEquals(EndReason.INTERRUPTED, command.endReason());

    pose = new Pose2d(4.6, 0, Rotation2d.kZero);
    command.initialize();
    for (int i = 0; i < 5; i++) assertFalse(loop());
    assertTrue(speeds.vxMetersPerSecond > 0.1);
    command.end(true);
    assertEquals(0.0, speeds.vxMetersPerSecond);
  }

  @Test
  void givesUpWhenBlocked() {
    pose = new Pose2d(4.6, 0, Rotation2d.kZero);
    stuck = true;
    command.initialize();
    int loops = 0;
    while (loops < 500 && !loop()) loops++;
    assertEquals(EndReason.TIMED_OUT, command.endReason());
    assertTrue(loops * DT > 1.0 && loops * DT < 2.5, "gave up after " + loops * DT);
  }

  @Test
  void plansAgainWhenThePathEndsFarAwayThenGivesUp() {
    pathEndsAtX = 1.0;
    command.initialize();
    for (int i = 0; i < 500 && !loop(); i++) {}
    assertEquals(3, paths.size());
    assertEquals(EndReason.NO_PATH, command.endReason());
  }

  @Test
  void goesStraightWhenThePathEndsNearby() {
    pathEndsAtX = 4.2;
    command.initialize();
    for (int i = 0; i < 500 && !loop(); i++) {}
    assertEquals(1, paths.size());
    assertEquals(EndReason.ON_TARGET, command.endReason());
  }

  private boolean loop() {
    SimHooks.stepTiming(DT);
    speedCommandsThisLoop = 0;
    command.execute();
    assertTrue(speedCommandsThisLoop <= 1, "drove twice in one loop");
    if (!stuck) {
      ChassisSpeeds field = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, pose.getRotation());
      pose =
          new Pose2d(
              pose.getX() + field.vxMetersPerSecond * DT,
              pose.getY() + field.vyMetersPerSecond * DT,
              pose.getRotation().plus(new Rotation2d(field.omegaRadiansPerSecond * DT)));
    }
    return command.isFinished();
  }

  private void drive(ChassisSpeeds robotSpeeds) {
    speeds = robotSpeeds;
    speedCommandsThisLoop++;
  }
}
